// Continuous guarded Servo teleoperation; J0 retains its collision-checked planner.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <action_msgs/srv/cancel_goal.hpp>
#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit_msgs/msg/servo_status.hpp>
#include <moveit_msgs/srv/servo_command_type.hpp>
#include <moveit_servo/servo_node.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <visualization_msgs/msg/interactive_marker_feedback.hpp>
#include <visualization_msgs/srv/get_interactive_markers.hpp>

#include "robot_moveit_core/trajectory_guard.hpp"

namespace robot_moveit_core
{
struct TeleopGate
{
  std::mutex motion;
  std::atomic<bool> j0_mode{false};
  std::atomic<bool> automation{false};
  std::atomic<std::int64_t> automation_heartbeat{0};
  std::atomic<bool> automation_failed{false};
  std::atomic<std::uint64_t> epoch{0};
  std::int64_t arm_busy_until_ns{0};  // protected by motion
  int active_arm{-1};  // protected by motion
};

class ArmMoveitNode
{
public:
  using MoveGroupInterface = moveit::planning_interface::MoveGroupInterface;
  using Pose = geometry_msgs::msg::Pose;
  using Trajectory = trajectory_msgs::msg::JointTrajectory;
  using CommandType = moveit_msgs::srv::ServoCommandType;
  using Markers = visualization_msgs::srv::GetInteractiveMarkers;

  ArmMoveitNode(const std::string & node_name, const std::string & group,
    const std::string & topic, const std::shared_ptr<TeleopGate> & gate)
  : node_(std::make_shared<rclcpp::Node>(node_name,
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true))),
    logger_(node_->get_logger()), move_group_(node_, group), gate_(gate),
    index_(group == "arm0" ? 0 : 1)
  {
    frame_ = parameter<std::string>("target_frame", "base_link");
    if (frame_ != move_group_.getRobotModel()->getModelFrame()) {
      throw std::runtime_error("target_frame must equal the robot model frame");
    }
    link_ = move_group_.getEndEffectorLink();
    state_ = std::make_unique<moveit::core::RobotState>(move_group_.getRobotModel());
    state_->setToDefaultValues();
    names_ = state_->getJointModelGroup(group)->getActiveJointModelNames();
    for (const auto * joint : state_->getRobotModel()->getActiveJointModels()) {
      for (const auto & name : joint->getVariableNames()) {joint_received_[name] = 0;}
    }
    max_translation_ = parameter<double>("max_target_translation", 0.30);
    if (!std::isfinite(max_translation_) || max_translation_ <= 0.0) {
      throw std::runtime_error("max_target_translation must be finite and positive");
    }
    command_client_ = node_->create_client<CommandType>("/servo_" + group + "/switch_command_type");
    pose_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>(
      "/" + group + "/servo_pose", rclcpp::QoS(1));
    trajectory_pub_ = node_->create_publisher<Trajectory>(
      "/" + group + "_controller/joint_trajectory", rclcpp::QoS(1));
    // All adapter callbacks use the default mutually exclusive callback group.
    joint_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) {
        if (msg->name.size() != msg->position.size()) {return;}
        const double age = (node_->now() - rclcpp::Time(msg->header.stamp)).seconds();
        if (!std::isfinite(age) || age > 0.2 || age < -0.05) {return;}
        for (std::size_t i = 0; i < msg->name.size(); ++i) {
          auto it = joint_received_.find(msg->name[i]);
          if (it == joint_received_.end()) {continue;}
          it->second = std::isfinite(msg->position[i]) ? steadyNs() : 0;
          if (it->second) {state_->setVariablePosition(it->first, msg->position[i]);}
        }
        state_->update();
      });
    target_sub_ = node_->create_subscription<Pose>(
      parameter<std::string>("target_pose_topic", topic), rclcpp::QoS(1),
      [this](Pose::ConstSharedPtr msg) {
        if (gate_->j0_mode.load() || gate_->automation.load()) {return;}
        Eigen::Quaterniond q(msg->orientation.w, msg->orientation.x, msg->orientation.y, msg->orientation.z);
        const Eigen::Vector3d p(msg->position.x, msg->position.y, msg->position.z);
        if (!p.allFinite() || !q.coeffs().allFinite() || !std::isfinite(q.norm()) || q.norm() < 1e-9) {
          pending_.reset(); input_valid_ = false;
          RCLCPP_WARN_THROTTLE(logger_, *node_->get_clock(), 2000, "Invalid target pose ignored");
          return;
        }
        q.normalize();
        Target target{*msg, node_->now(), steadyNs(), gate_->epoch.load()};
        target.pose.orientation.x = q.x(); target.pose.orientation.y = q.y();
        target.pose.orientation.z = q.z(); target.pose.orientation.w = q.w();
        pending_ = target;
      });
    raw_sub_ = node_->create_subscription<Trajectory>(
      "/" + group + "/servo_trajectory", rclcpp::QoS(1),
      [this](Trajectory::ConstSharedPtr msg) {relay(*msg);});
    status_sub_ = node_->create_subscription<moveit_msgs::msg::ServoStatus>(
      "/servo_" + group + "/status", rclcpp::QoS(10),
      [this](moveit_msgs::msg::ServoStatus::ConstSharedPtr msg) {
        status_ = msg->code;
        if (status_ != 0) {
          RCLCPP_WARN_THROTTLE(logger_, *node_->get_clock(), 2000, "Servo: %s", msg->message.c_str());
        }
      });
    timer_ = node_->create_wall_timer(std::chrono::milliseconds(10), [this]() {tick();});
    RCLCPP_INFO(logger_, "%s: newest pose only; Servo 100 Hz, input timeout 0.35 s; collision, singularity and joint guards ON",
      group.c_str());
  }

  rclcpp::Node::SharedPtr get_node() const {return node_;}

private:
  struct Target {Pose pose; rclcpp::Time stamp; std::int64_t received; std::uint64_t epoch;};

  static std::int64_t steadyNs()
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  template<typename T> T parameter(const std::string & name, const T & value)
  {
    if (!node_->has_parameter(name)) {node_->declare_parameter<T>(name, value);}
    return node_->get_parameter(name).get_value<T>();
  }

  bool freshState() const
  {
    const auto now = steadyNs();
    return !joint_received_.empty() && std::all_of(joint_received_.begin(), joint_received_.end(),
      [now](const auto & entry) {return entry.second > 0 && now - entry.second < 200000000;});
  }

  void extendBusy(std::int64_t deadline)
  {gate_->arm_busy_until_ns = std::max(gate_->arm_busy_until_ns, deadline);}

  // Caller owns the motion lock; publish once when an active stream stops.
  void hold()
  {
    if (!streaming_) {return;}
    Trajectory msg;
    msg.joint_names = names_;
    trajectory_msgs::msg::JointTrajectoryPoint point;
    for (const auto & name : names_) {point.positions.push_back(state_->getVariablePosition(name));}
    point.velocities.assign(names_.size(), 0.0);
    point.time_from_start.nanosec = 50000000;
    msg.points.push_back(point);
    trajectory_pub_->publish(msg);
    streaming_ = false;
    extendBusy(steadyNs() + 250000000);
  }

  void initializeCommandMode()
  {
    if (request_pending_ && steadyNs() - request_time_ > 2000000000) {
      command_client_->remove_pending_request(request_id_); request_pending_ = false;
    }
    if (request_pending_ || !command_client_->service_is_ready()) {return;}
    auto request = std::make_shared<CommandType::Request>();
    request->command_type = CommandType::Request::POSE;
    request_pending_ = true; request_time_ = steadyNs();
    const auto result = command_client_->async_send_request(request,
      [this](rclcpp::Client<CommandType>::SharedFuture future) {
        ready_ = future.get()->success; request_pending_ = false;
        if (ready_) {RCLCPP_INFO(logger_, "Servo POSE command mode ready");}
      });
    request_id_ = result.request_id;
  }

  void tick()
  {
    std::unique_lock<std::mutex> motion(gate_->motion, std::try_to_lock);
    if (!motion.owns_lock()) {return;}
    if (gate_->automation.load()) {
      pending_.reset(); input_valid_ = false; epoch_ = gate_->epoch.load();
      if (steadyNs() - gate_->automation_heartbeat.load() > 500000000 && !automation_held_) {
        streaming_ = true; hold(); automation_held_ = true;
      }
      return;
    }
    automation_held_ = false;
    const auto epoch = gate_->epoch.load();
    if (epoch_ != epoch || gate_->j0_mode.load()) {
      pending_.reset(); input_valid_ = false; epoch_ = epoch; hold(); return;
    }
    if (!freshState() || !input_valid_ || steadyNs() - input_received_ > 500000000 ||
      status_ == -1 || status_ == 2 || status_ == 5 || status_ == 6) {hold();}
    if (!ready_) {initializeCommandMode(); return;}
    if (!pending_ || !freshState()) {return;}
    const auto target = *pending_; pending_.reset();
    if (target.epoch != epoch || steadyNs() - target.received > 300000000) {return;}
    if (gate_->active_arm != index_ && gate_->arm_busy_until_ns > steadyNs()) {return;}
    const auto & p = target.pose.position;
    if ((Eigen::Vector3d(p.x, p.y, p.z) - state_->getGlobalLinkTransform(link_).translation()).norm() > max_translation_) {
      input_valid_ = false; hold();
      RCLCPP_WARN_THROTTLE(logger_, *node_->get_clock(), 2000, "Rejected gross position jump; re-sync input");
      return;
    }
    gate_->active_arm = index_; input_valid_ = true; input_received_ = target.received;
    extendBusy(target.received + 900000000);
    goal_.header.frame_id = frame_; goal_.header.stamp = target.stamp; goal_.pose = target.pose;
    // Publish once per input. Servo tracks at 100 Hz without renewing old timestamps.
    pose_pub_->publish(goal_);
    publishGoalFeedback();
  }

  void relay(const Trajectory & msg)
  {
    std::unique_lock<std::mutex> motion(gate_->motion, std::try_to_lock);
    if (!motion.owns_lock()) {return;}
    if (gate_->automation.load()) {return;}
    if (!input_valid_ || gate_->j0_mode.load() || epoch_ != gate_->epoch.load() ||
      gate_->active_arm != index_ || !freshState() || steadyNs() - input_received_ > 500000000 ||
      status_ == -1 || status_ == 2 || status_ == 5 || status_ == 6) {hold(); return;}
    bool valid = msg.joint_names == names_ && !msg.points.empty();
    double previous = -1.0;
    for (const auto & point : msg.points) {
      const double t = rclcpp::Duration(point.time_from_start).seconds();
      valid = valid && t >= 0.0 && t > previous && point.positions.size() == names_.size();
      previous = t;
      for (double v : point.velocities) {valid = valid && std::isfinite(v);}
      for (double v : point.accelerations) {valid = valid && std::isfinite(v);}
      if (point.positions.size() != names_.size()) {continue;}
      for (std::size_t i = 0; i < names_.size(); ++i) {
        const double p = point.positions[i];
        const auto & bounds = state_->getRobotModel()->getVariableBounds(names_[i]);
        valid = valid && std::isfinite(p) && std::abs(p - state_->getVariablePosition(names_[i])) <= 0.2 &&
          (!bounds.position_bounded_ || (p >= bounds.min_position_ && p <= bounds.max_position_));
      }
    }
    double horizon = 0.0;
    if (valid) {
      horizon = (rclcpp::Time(msg.header.stamp) + rclcpp::Duration(msg.points.back().time_from_start) - node_->now()).seconds();
      valid = horizon > 0.0 && horizon <= 0.25;
    }
    if (!valid) {
      input_valid_ = false; hold();
      RCLCPP_WARN_THROTTLE(logger_, *node_->get_clock(), 2000, "Rejected malformed, expired or excessive Servo trajectory");
      return;
    }
    trajectory_pub_->publish(msg); streaming_ = true;
    extendBusy(steadyNs() + static_cast<std::int64_t>((horizon + 0.25) * 1e9));
  }

  void publishGoalFeedback()
  {
    // RViz's normal dragging interface; no remote plan/execute switch is enabled.
    if (steadyNs() - marker_discovery_ns_ > 1000000000) {
      marker_discovery_ns_ = steadyNs();
      for (const auto & [name, types] : node_->get_service_names_and_types()) {
        if (name.find("robot_interaction_interactive_marker_topic/get_interactive_markers") == std::string::npos ||
          std::find(types.begin(), types.end(), "visualization_msgs/srv/GetInteractiveMarkers") == types.end()) {continue;}
        marker_client_ = node_->create_client<Markers>(name);
        if (!marker_client_->service_is_ready()) {continue;}
        const auto prefix = name.substr(0, name.rfind('/'));
        marker_client_->async_send_request(std::make_shared<Markers::Request>(),
          [this, prefix](rclcpp::Client<Markers>::SharedFuture future) {
            marker_name_.clear();
            for (const auto & marker : future.get()->markers) {
              if (marker.name == "EE:goal_" + link_) {
                marker_name_ = marker.name;
                marker_pub_ = node_->create_publisher<visualization_msgs::msg::InteractiveMarkerFeedback>(
                  prefix + "/feedback", rclcpp::SystemDefaultsQoS());
                break;
              }
            }
            sendGoalFeedback();
          });
        break;
      }
    }
    sendGoalFeedback();
  }

  void sendGoalFeedback()
  {
    if (!marker_pub_ || marker_name_.empty() || gate_->j0_mode.load() || epoch_ != gate_->epoch.load() ||
      steadyNs() - input_received_ > 300000000) {return;}
    visualization_msgs::msg::InteractiveMarkerFeedback feedback;
    feedback.header = goal_.header; feedback.client_id = "armpilot_teleop";
    feedback.marker_name = marker_name_;
    feedback.event_type = visualization_msgs::msg::InteractiveMarkerFeedback::POSE_UPDATE;
    feedback.pose = goal_.pose; marker_pub_->publish(feedback);
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Logger logger_;
  MoveGroupInterface move_group_;
  std::shared_ptr<TeleopGate> gate_;
  int index_, status_{0};
  std::uint64_t epoch_{0};
  std::unique_ptr<moveit::core::RobotState> state_;
  std::vector<std::string> names_;
  std::map<std::string, std::int64_t> joint_received_;
  std::string frame_, link_, marker_name_;
  double max_translation_;
  std::optional<Target> pending_;
  bool automation_held_{false};
  bool ready_{false}, request_pending_{false}, input_valid_{false}, streaming_{false};
  std::int64_t request_time_{0}, request_id_{0}, input_received_{0}, marker_discovery_ns_{0};
  geometry_msgs::msg::PoseStamped goal_;
  rclcpp::Client<CommandType>::SharedPtr command_client_;
  rclcpp::Client<Markers>::SharedPtr marker_client_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<visualization_msgs::msg::InteractiveMarkerFeedback>::SharedPtr marker_pub_;
  rclcpp::Publisher<Trajectory>::SharedPtr trajectory_pub_;
  rclcpp::Subscription<Pose>::SharedPtr target_sub_;
  rclcpp::Subscription<Trajectory>::SharedPtr raw_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<moveit_msgs::msg::ServoStatus>::SharedPtr status_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

// J0 retains a collision-checked, bounded, single-joint planned path.
class J0MoveitNode
{
public:
  explicit J0MoveitNode(const std::shared_ptr<TeleopGate> & gate)
  : node_(std::make_shared<rclcpp::Node>("hello_moveit_j0",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true))),
    move_group_(node_, "j0"), gate_(gate)
  {
    mode_pub_ = node_->create_publisher<std_msgs::msg::Bool>(
      "/teleop/j0_active", rclcpp::QoS(1).transient_local());
    publishMode();
    automation_pub_ = node_->create_publisher<std_msgs::msg::Bool>(
      "/teleop/automation_active", rclcpp::QoS(1).transient_local());
    std_msgs::msg::Bool automation_state; automation_state.data = gate_->automation.load();
    automation_pub_->publish(automation_state);
    cancel_client_ = node_->create_client<action_msgs::srv::CancelGoal>("/execute_trajectory/_action/cancel_goal");
    automation_service_ = node_->create_service<std_srvs::srv::SetBool>(
      "/teleop/automation_mode", [this](const std_srvs::srv::SetBool::Request::SharedPtr req,
        std_srvs::srv::SetBool::Response::SharedPtr res) {
        std::unique_lock<std::mutex> motion(gate_->motion, std::try_to_lock);
        const auto now = std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::steady_clock::now().time_since_epoch()).count();
        if (!motion.owns_lock()) {res->message = "Motion busy"; return;}
        if (req->data && (gate_->automation.load() || gate_->j0_mode.load() || gate_->arm_busy_until_ns > now)) {
          res->message = "Release teleop and J0 mode, wait for stop; automation may already own control"; return;
        }
        gate_->automation.store(req->data); ++gate_->epoch;
        std_msgs::msg::Bool state; state.data = req->data; automation_pub_->publish(state);
        gate_->automation_failed.store(false); gate_->automation_heartbeat.store(now);
        res->success = true; res->message = req->data ? "Automation exclusive control acquired" : "Teleop released; re-sync input";
      });
    heartbeat_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
      "/teleop/automation_heartbeat", rclcpp::QoS(1), [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
        if (msg->data && gate_->automation.load() && !gate_->automation_failed.load()) {
          gate_->automation_heartbeat.store(std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count());
        }
      });
    watchdog_ = node_->create_wall_timer(std::chrono::milliseconds(50), [this]() {
      const auto now = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
      if (gate_->automation.load() && now - gate_->automation_heartbeat.load() > 500000000 &&
        !gate_->automation_failed.exchange(true)) {
        if (cancel_client_->service_is_ready()) {cancel_client_->async_send_request(std::make_shared<action_msgs::srv::CancelGoal::Request>());}
        RCLCPP_ERROR(node_->get_logger(), "Automation heartbeat lost; cancel requested, arm hold, TELEOP REMAINS LOCKED");
      }
    });
    mode_service_ = node_->create_service<std_srvs::srv::SetBool>(
      "/teleop/j0_mode", [this](const std_srvs::srv::SetBool::Request::SharedPtr req,
        std_srvs::srv::SetBool::Response::SharedPtr res) {
        std::unique_lock<std::mutex> motion(gate_->motion, std::try_to_lock);
        if (!motion.owns_lock()) {
          res->message = "Motion busy; wait for completion and retry mode switch"; return;
        }
        const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::steady_clock::now().time_since_epoch()).count();
        if (gate_->automation.load()) {res->message = "Automation owns motion"; return;}
        if (req->data && gate_->arm_busy_until_ns > now_ns) {
          res->message = "Arm Servo busy; release arm input, wait for stop, and retry"; return;
        }
        gate_->j0_mode.store(req->data); ++gate_->epoch;
        res->success = true;
        res->message = req->data ? "J0 mode: arm teleop paused" : "Arm mode: re-sync phone reference";
        publishMode();
        RCLCPP_INFO(node_->get_logger(), "%s", res->message.c_str());
      });
    target_sub_ = node_->create_subscription<std_msgs::msg::Float64>(
      "/j0/target_angle", rclcpp::QoS(1), [this](std_msgs::msg::Float64::SharedPtr msg) {
        const auto epoch = gate_->epoch.load();
        if (!gate_->j0_mode.load() || gate_->automation.load()) {return;}
        std::lock_guard<std::mutex> lock(pending_mutex_);
        pending_ = std::make_pair(msg->data, epoch);
      });
    motion_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    timer_ = node_->create_wall_timer(std::chrono::milliseconds(20), [this]() {
      std::unique_lock<std::mutex> motion(gate_->motion, std::try_to_lock);
      if (!motion.owns_lock()) {return;}
      std::optional<std::pair<double, std::uint64_t>> target;
      {std::lock_guard<std::mutex> lock(pending_mutex_); target.swap(pending_);}
      if (target && !gate_->automation.load() && gate_->j0_mode.load() && target->second == gate_->epoch.load()) {execute(target->first);}
    }, motion_group_);
    RCLCPP_INFO(node_->get_logger(),
      "J0 ready: /j0/target_angle radians; /teleop/j0_mode; +/-30 deg, max step 10 deg, collision checks ON");
  }

  rclcpp::Node::SharedPtr get_node() const {return node_;}

private:
  void publishMode()
  {
    std_msgs::msg::Bool msg; msg.data = gate_->j0_mode.load(); mode_pub_->publish(msg);
  }

  void execute(double angle)
  {
    const auto logger = node_->get_logger();
    constexpr double range = M_PI / 6.0;
    constexpr double max_delta = M_PI / 18.0;
    if (!std::isfinite(angle) || std::abs(angle) > range + 1e-9) {
      RCLCPP_WARN(logger, "J0 target rejected: allowed range +/-30 deg; no motion"); return;
    }
    auto state = move_group_.getCurrentState(1.0);
    if (!state) {RCLCPP_WARN(logger, "J0 state unavailable; no motion"); return;}
    const double initial = state->getVariablePosition("J0");
    if (std::abs(angle - initial) > max_delta + 1e-9) {
      RCLCPP_WARN(logger, "J0 target rejected: more than 10 deg from actual angle; no motion"); return;
    }
    if (std::abs(angle - initial) < 1e-5) {return;}
    move_group_.setStartState(*state);
    move_group_.setPlanningPipelineId("ompl"); move_group_.setPlannerId("RRTConnect");
    move_group_.setPlanningTime(1.0); move_group_.setGoalJointTolerance(1e-6);
    move_group_.setMaxVelocityScalingFactor(0.15); move_group_.setMaxAccelerationScalingFactor(0.15);
    if (!move_group_.setJointValueTarget(std::map<std::string, double>{{"J0", angle}})) {
      RCLCPP_WARN(logger, "J0 target violates joint bounds; no motion"); return;
    }
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    if (!move_group_.plan(plan)) {
      RCLCPP_WARN(logger, "J0 collision/path planning failed; no motion"); return;
    }
    MotionLimits limits; limits.max_step = 0.10;
    // One DOF needs no collision-avoiding detour.
    limits.max_excursion = std::abs(angle - initial) + 1e-4;
    limits.max_travel = std::abs(angle - initial) + 1e-4;
    const auto & trajectory = plan.trajectory.joint_trajectory;
    const auto check = checkTrajectory(trajectory, {"J0"}, {initial}, limits);
    if (!check.ok || std::abs(trajectory.points.back().positions.front() - angle) > 1e-4) {
      RCLCPP_WARN(logger, "J0 trajectory rejected: %s; no motion", check.reason.c_str()); return;
    }
    const auto result = move_group_.execute(plan.trajectory);
    if (result) {RCLCPP_INFO(logger, "J0 execution succeeded: %.2f deg", angle * 180.0 / M_PI);}
    else {RCLCPP_WARN(logger, "J0 execution failed (code=%d)", result.val);}
  }

  rclcpp::Node::SharedPtr node_;
  moveit::planning_interface::MoveGroupInterface move_group_;
  std::shared_ptr<TeleopGate> gate_;
  std::mutex pending_mutex_;
  std::optional<std::pair<double, std::uint64_t>> pending_;
  rclcpp::Client<action_msgs::srv::CancelGoal>::SharedPtr cancel_client_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr automation_service_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr heartbeat_sub_;
  rclcpp::TimerBase::SharedPtr watchdog_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr mode_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr automation_pub_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr mode_service_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr target_sub_;
  rclcpp::CallbackGroup::SharedPtr motion_group_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace robot_moveit_core

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto gate = std::make_shared<robot_moveit_core::TeleopGate>();
  auto arm0 = std::make_shared<robot_moveit_core::ArmMoveitNode>(
    "hello_moveit_arm0", "arm0", "arm0/targetpose", gate);
  auto arm1 = std::make_shared<robot_moveit_core::ArmMoveitNode>(
    "hello_moveit_arm1", "arm1", "arm1/targetpose", gate);
  auto j0 = std::make_shared<robot_moveit_core::J0MoveitNode>(gate);
  const auto make_servo = [](const rclcpp::Node::SharedPtr & source, const std::string & group) {
      std::map<std::string, rclcpp::Parameter> values;
      for (const auto & [name, value] : source->get_node_parameters_interface()->get_parameter_overrides()) {
        values.emplace(name, rclcpp::Parameter(name, value));
      }
      const auto set = [&values](const std::string & key, const auto & value) {
          const auto name = "moveit_servo." + key;
          values.insert_or_assign(name, rclcpp::Parameter(name, value));
        };
      set("move_group_name", group);
      set("command_out_topic", "/" + group + "/servo_trajectory");
      set("pose_command_in_topic", "/" + group + "/servo_pose");
      set("monitored_planning_scene_topic", std::string("/monitored_planning_scene"));
      set("is_primary_planning_scene_monitor", false);
      set("publish_period", 0.01); set("incoming_command_timeout", 0.35);
      set("max_expected_latency", 0.1); set("check_collisions", true);
      set("collision_check_rate", 50.0); set("use_smoothing", true);
      set("scale.linear", 0.15); set("scale.rotational", 0.35);
      set("pose_tracking.linear_tolerance", 0.001); set("pose_tracking.angular_tolerance", 0.01);
      // MoveIt Servo defaults (17/30) assume longer arms; this arm geometry has a
      // Jacobian condition-number floor near 18.4, so default 30 halted ordinary
      // bent poses. Keep deceleration and a finite hard stop calibrated for this
      // robot; truly straight/aligned singular poses have far higher values.
      set("lower_singularity_threshold", 40.0);
      set("hard_stop_singularity_threshold", 80.0);
      // RViz only shows a collision on actual overlap/contact. Servo's default
      // proximity margins (10 mm self / 20 mm scene) decelerated the arm while
      // RViz still showed a collision-free path. Keep collision checking and
      // its hard stop on real collision, but remove the pre-contact margins so
      // Servo stops exactly when the robot actually collides.
      // Servo requires a value strictly greater than 0; 0.1 mm is the minimum
      // practical pre-contact margin, so stopping is effectively on real contact.
      set("self_collision_proximity_threshold", 0.0001);
      set("scene_collision_proximity_threshold", 0.0001);
      double scaling = 0.8;
      source->get_parameter_or("teleop_velocity_scaling", scaling, scaling);
      if (!std::isfinite(scaling) || scaling <= 0.0 || scaling > 1.0) {
        throw std::runtime_error("teleop_velocity_scaling must be in (0, 1]");
      }
      set("override_velocity_scaling_factor", scaling);
      std::vector<rclcpp::Parameter> overrides;
      for (const auto & [name, value] : values) {overrides.push_back(value);}
      rclcpp::NodeOptions options;
      options.automatically_declare_parameters_from_overrides(true); options.parameter_overrides(overrides);
      options.arguments({"--ros-args", "-r", "__node:=servo_" + group});
      return std::make_shared<moveit_servo::ServoNode>(options);
    };
  auto servo0 = make_servo(arm0->get_node(), "arm0");
  auto servo1 = make_servo(arm1->get_node(), "arm1");
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 8);
  executor.add_node(arm0->get_node()); executor.add_node(arm1->get_node()); executor.add_node(j0->get_node());
  executor.add_node(servo0->get_node_base_interface()); executor.add_node(servo1->get_node_base_interface());
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
