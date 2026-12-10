// Small-step Cartesian teleoperation. Global obstacle-avoiding planning belongs
// in RViz, not in the fallback path of a continuous phone input stream.
#include <algorithm>
#include <atomic>
#include <mutex>
#include <optional>
#include <chrono>
#include <cmath>
#include <functional>
#include <future>
#include <limits>
#include <memory>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <moveit_msgs/msg/display_trajectory.hpp>
#include <moveit_msgs/srv/get_cartesian_path.hpp>
#include <moveit_msgs/srv/get_position_ik.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>

#include "robot_moveit_core/trajectory_guard.hpp"

namespace robot_moveit_core
{
// All teleop executors share one motion lock. A mode epoch invalidates queued
// commands across J0/arm mode changes; receiving targets never blocks on motion.
struct TeleopGate
{
  std::mutex motion;
  std::atomic<bool> j0_mode{false};
  std::atomic<std::uint64_t> epoch{0};
};

class ArmMoveitNode
{
public:
  using MoveGroupInterface = moveit::planning_interface::MoveGroupInterface;
  using Cartesian = moveit_msgs::srv::GetCartesianPath;

  ArmMoveitNode(
    const std::string & node_name, const std::string & planning_group,
    const std::string & target_topic, const std::shared_ptr<TeleopGate> & gate)
  : node_(std::make_shared<rclcpp::Node>(
      node_name, rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true))),
    logger_(node_->get_logger()), move_group_interface_(node_, planning_group)
  {
    gate_ = gate;
    const auto topic = parameter<std::string>("target_pose_topic", target_topic);
    frame_ = parameter<std::string>("target_frame", "base_link");
    if (frame_ != move_group_interface_.getRobotModel()->getModelFrame()) {
      throw std::runtime_error("target_frame must equal the robot model frame");
    }
    move_group_interface_.setPoseReferenceFrame(frame_);
    link_ = move_group_interface_.getEndEffectorLink();
    translation_step_ = positive("cartesian_translation_step", 0.002);
    rotation_step_ = positive("cartesian_rotation_step", 0.0174532925199433);
    max_translation_ = positive("max_target_translation", 0.06);
    max_rotation_ = positive("max_target_rotation", 0.523598775598299);
    limits_.max_step = positive("max_joint_step", 0.20);
    limits_.max_excursion = positive("max_joint_excursion", 1.0);
    limits_.max_travel = positive("max_joint_travel", 1.2);
    velocity_ = positive("teleop_velocity_scaling", 0.8);
    acceleration_ = positive("teleop_acceleration_scaling", 0.8);
    if (velocity_ > 1.0 || acceleration_ > 1.0) {
      throw std::runtime_error("teleop scaling factors must be in (0, 1]");
    }
    // The motion timer has its own group. Target intake, state monitoring and
    // service callbacks remain runnable during planning/execution.
    callback_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    cartesian_client_ = node_->create_client<Cartesian>("/compute_cartesian_path");
    ik_client_ = node_->create_client<moveit_msgs::srv::GetPositionIK>("/compute_ik");
    enable_ptp_ = parameter<bool>("enable_local_ptp_recovery", true);
    target_sub_ = node_->create_subscription<geometry_msgs::msg::Pose>(
      topic, rclcpp::QoS(1),
      [this](geometry_msgs::msg::Pose::SharedPtr msg) {
        const auto epoch = gate_->epoch.load();
        if (gate_->j0_mode.load()) {return;}
        std::lock_guard<std::mutex> lock(pending_mutex_);
        pending_ = std::make_pair(msg, epoch);
      });
    trajectory_preview_pub_ = node_->create_publisher<moveit_msgs::msg::DisplayTrajectory>(
      "display_planned_path", rclcpp::QoS(10));
    target_timer_ = node_->create_wall_timer(std::chrono::milliseconds(20), [this]() {
      std::unique_lock<std::mutex> motion(gate_->motion, std::try_to_lock);
      if (!motion.owns_lock()) {return;}
      std::optional<std::pair<geometry_msgs::msg::Pose::SharedPtr, std::uint64_t>> target;
      {
        std::lock_guard<std::mutex> lock(pending_mutex_);
        target.swap(pending_);
      }
      if (target && !gate_->j0_mode.load() && target->second == gate_->epoch.load()) {
        onTargetPose(target->first);
      }
    }, callback_group_);
    RCLCPP_INFO(logger_, "Listening for target poses on '%s' (planning group: '%s'); "
      "mode=continuous Cartesian + bounded local PTP recovery, collision checks ON, no OMPL fallback", topic.c_str(),
      planning_group.c_str());
  }

  rclcpp::Node::SharedPtr get_node() const {return node_;}

private:
  template<typename T>
  T parameter(const std::string & name, const T & value)
  {
    if (!node_->has_parameter(name)) {
      node_->declare_parameter<T>(name, value);
    }
    return node_->get_parameter(name).get_value<T>();
  }

  double positive(const std::string & name, double value)
  {
    value = parameter<double>(name, value);
    if (!std::isfinite(value) || value <= 0.0) {
      throw std::runtime_error(name + " must be finite and positive");
    }
    return value;
  }

  void onTargetPose(const geometry_msgs::msg::Pose::SharedPtr msg)
  {
    const auto & q = msg->orientation;
    Eigen::Quaterniond target_q(q.w, q.x, q.y, q.z);
    const Eigen::Vector3d target_p(msg->position.x, msg->position.y, msg->position.z);
    if (!target_p.allFinite() || !target_q.coeffs().allFinite() ||
      !std::isfinite(target_q.norm()) || target_q.norm() < 1e-9)
    {
      RCLCPP_WARN(logger_, "Rejected invalid target pose; no motion executed");
      return;
    }
    target_q.normalize();
    const auto state = move_group_interface_.getCurrentState(1.0);
    if (!state) {
      RCLCPP_ERROR(logger_, "No fresh current robot state; no motion executed");
      return;
    }
    state->update();
    const auto & start_tf = state->getGlobalLinkTransform(link_);
    const Eigen::Vector3d start_p = start_tf.translation();
    const Eigen::Quaterniond start_q(start_tf.rotation());
    const double distance = (target_p - start_p).norm();
    const double angle = start_q.angularDistance(target_q);
    RCLCPP_INFO(logger_, "Target delta: %.2f mm, %.2f deg", distance * 1000.0, angle * 180.0 / M_PI);
    if (distance < 0.0005 && angle < 0.002) {
      RCLCPP_INFO(logger_, "Target already reached; no motion needed");
      return;
    }
    if (distance > max_translation_ || angle > max_rotation_) {
      RCLCPP_WARN(logger_, "Rejected distant teleop target (> %.0f mm or %.0f deg); "
        "stop input, wait, press r and re-align. No motion executed",
        max_translation_ * 1000.0, max_rotation_ * 180.0 / M_PI);
      return;
    }
    auto request = std::make_shared<Cartesian::Request>();
    request->header.frame_id = frame_;
    request->header.stamp = node_->now();
    moveit::core::robotStateToRobotStateMsg(*state, request->start_state);
    request->group_name = move_group_interface_.getName();
    request->link_name = link_;
    request->max_step = translation_step_;
    request->avoid_collisions = true;
    request->max_velocity_scaling_factor = velocity_;
    request->max_acceleration_scaling_factor = acceleration_;
    // Include explicit SLERP samples, including pure rotation. Do not depend
    // on the service's implicit translation-to-rotation resolution ratio.
    const auto count = static_cast<std::size_t>(std::max(
      1.0, std::ceil(std::max(distance / translation_step_, angle / rotation_step_))));
    if (count > 2000) {
      RCLCPP_ERROR(logger_, "Too many Cartesian samples; no motion executed");
      return;
    }
    for (std::size_t i = 1; i <= count; ++i) {
      const double fraction = static_cast<double>(i) / count;
      const Eigen::Vector3d p = start_p + fraction * (target_p - start_p);
      const auto rotation = start_q.slerp(fraction, target_q);
      geometry_msgs::msg::Pose waypoint;
      waypoint.position.x = p.x(); waypoint.position.y = p.y(); waypoint.position.z = p.z();
      waypoint.orientation.x = rotation.x(); waypoint.orientation.y = rotation.y();
      waypoint.orientation.z = rotation.z(); waypoint.orientation.w = rotation.w();
      request->waypoints.push_back(waypoint);
    }
    if (!cartesian_client_->wait_for_service(std::chrono::seconds(1))) {
      RCLCPP_ERROR(logger_, "Cartesian service unavailable; no motion executed");
      return;
    }
    auto future = cartesian_client_->async_send_request(request);
    if (future.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
      cartesian_client_->remove_pending_request(future);
      RCLCPP_ERROR(logger_, "Cartesian planning timed out; no motion executed");
      return;
    }
    const auto response = future.get();
    if (response->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS ||
      !std::isfinite(response->fraction) || response->fraction < 1.0 - 1e-6)
    {
      RCLCPP_WARN(logger_, "Cartesian path incomplete: %.1f%%, code=%d; NO partial execution. "
        "This is a local path/IK/collision failure, not proof of physical unreachability.",
        response->fraction * 100.0,
        response->error_code.val);
      if (enable_ptp_ && response->error_code.val == moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
        RCLCPP_INFO(logger_, "Trying bounded nearby IK + PTP; no random OMPL fallback");
        recoverLocalPTP(state, target_p, target_q);
      }
      return;
    }
    executeChecked(response->solution, state, target_p, target_q, "Cartesian");
  }

  bool executeChecked(
    const moveit_msgs::msg::RobotTrajectory & solution,
    const moveit::core::RobotStatePtr & state,
    const Eigen::Vector3d & target_p, const Eigen::Quaterniond & target_q,
    const char * method)
  {
    const auto * group = state->getJointModelGroup(move_group_interface_.getName());
    std::vector<double> start_positions;
    state->copyJointGroupPositions(group, start_positions);
    const auto & trajectory = solution.joint_trajectory;
    const auto check = checkTrajectory(trajectory, group->getVariableNames(), start_positions, limits_);
    RCLCPP_INFO(logger_, "%s; max joint step=%.3f, excursion=%.3f, travel=%.3f rad",
      method, check.step, check.excursion, check.travel);
    if (!check.ok) {
      RCLCPP_WARN(logger_, "Trajectory rejected: %s; no motion executed", check.reason.c_str());
      return false;
    }
    // Independently check final FK: a nominal fraction of 1 must actually reach
    // the requested pose, not just an approximate IK solution.
    auto endpoint = *state;
    endpoint.setVariablePositions(trajectory.joint_names, trajectory.points.back().positions);
    endpoint.update();
    const auto & end_tf = endpoint.getGlobalLinkTransform(link_);
    if ((end_tf.translation() - target_p).norm() > 0.001 ||
      Eigen::Quaterniond(end_tf.rotation()).angularDistance(target_q) > 0.01)
    {
      RCLCPP_WARN(logger_, "Planned endpoint outside pose tolerance; no motion executed");
      return false;
    }
    // A small wrist command must not make a large tool-space excursion either.
    const auto & start_tf = state->getGlobalLinkTransform(link_);
    const double radius = (target_p - start_tf.translation()).norm() + 0.01;
    const Eigen::Quaterniond start_q(start_tf.rotation());
    const double angle_limit = start_q.angularDistance(target_q) + 0.0872664626;
    for (const auto & point : trajectory.points) {
      endpoint.setVariablePositions(trajectory.joint_names, point.positions);
      endpoint.update();
      const auto & tf = endpoint.getGlobalLinkTransform(link_);
      if ((tf.translation() - start_tf.translation()).norm() > radius ||
        start_q.angularDistance(Eigen::Quaterniond(tf.rotation())) > angle_limit)
      {
        RCLCPP_WARN(logger_, "Rejected tool-space detour; no motion executed");
        return false;
      }
    }
    // Match MoveIt's RViz MotionPlanning trajectory topic. Publish only after
    // trajectory and FK guards accept this exact path, immediately before execution.
    moveit_msgs::msg::DisplayTrajectory preview;
    preview.model_id = move_group_interface_.getRobotModel()->getName();
    moveit::core::robotStateToRobotStateMsg(*state, preview.trajectory_start);
    preview.trajectory.push_back(solution);
    trajectory_preview_pub_->publish(preview);
    RCLCPP_INFO(logger_, "%s path accepted; orange RViz preview published; executing...", method);
    const auto result = move_group_interface_.execute(solution);
    if (!result) {
      RCLCPP_ERROR(logger_, "Execution failed (code=%d)", result.val);
      return false;
    }
    RCLCPP_INFO(logger_, "Execution succeeded.");
    return true;
  }

  void recoverLocalPTP(
    const moveit::core::RobotStatePtr & state,
    const Eigen::Vector3d & target_p, const Eigen::Quaterniond & target_q)
  {
    using IK = moveit_msgs::srv::GetPositionIK;
    if (!ik_client_->wait_for_service(std::chrono::seconds(1))) {
      RCLCPP_WARN(logger_, "Local recovery IK service unavailable");
      return;
    }
    const auto * group = state->getJointModelGroup(move_group_interface_.getName());
    const auto & names = group->getVariableNames();
    std::vector<double> initial, best;
    state->copyJointGroupPositions(group, initial);
    double best_cost = std::numeric_limits<double>::infinity();
    // Several bounded, reproducible seeds, NOT unrestricted random joint states.
    for (int attempt = 0; attempt < 6; ++attempt) {
      auto request = std::make_shared<IK::Request>();
      auto & ik = request->ik_request;
      ik.group_name = move_group_interface_.getName();
      ik.ik_link_name = link_;
      ik.avoid_collisions = true;
      ik.timeout.nanosec = 100000000;
      ik.pose_stamped.header.frame_id = frame_;
      auto & pose = ik.pose_stamped.pose;
      pose.position.x = target_p.x(); pose.position.y = target_p.y(); pose.position.z = target_p.z();
      pose.orientation.x = target_q.x(); pose.orientation.y = target_q.y();
      pose.orientation.z = target_q.z(); pose.orientation.w = target_q.w();
      auto seed = *state;
      auto positions = initial;
      for (std::size_t j = 0; j < positions.size(); ++j) {
        if (attempt > 0) {
          positions[j] += 0.10 * std::sin((attempt + 1) * (j + 1));
        }
        moveit_msgs::msg::JointConstraint constraint;
        constraint.joint_name = names[j];
        constraint.position = initial[j];
        constraint.tolerance_above = limits_.max_excursion;
        constraint.tolerance_below = limits_.max_excursion;
        constraint.weight = 1.0;
        ik.constraints.joint_constraints.push_back(constraint);
      }
      seed.setJointGroupPositions(group, positions);
      seed.enforceBounds(group);
      moveit::core::robotStateToRobotStateMsg(seed, ik.robot_state);
      auto future = ik_client_->async_send_request(request);
      if (future.wait_for(std::chrono::seconds(1)) != std::future_status::ready) {
        ik_client_->remove_pending_request(future);
        continue;
      }
      const auto response = future.get();
      if (response->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
        continue;
      }
      auto candidate = *state;
      moveit::core::robotStateMsgToRobotState(response->solution, candidate);
      std::vector<double> values;
      candidate.copyJointGroupPositions(group, values);
      double cost = 0.0;
      bool bounded = true;
      for (std::size_t j = 0; j < values.size(); ++j) {
        const double delta = values[j] - initial[j];
        bounded = bounded && std::isfinite(delta) && std::abs(delta) <= limits_.max_excursion;
        cost += delta * delta;
      }
      if (bounded && cost < best_cost) {
        best = values;
        best_cost = cost;
      }
    }
    if (best.empty()) {
      RCLCPP_WARN(logger_, "No nearby collision-free IK found in 6 bounded seed attempts; "
        "no motion. This is not proof that the pose is physically unreachable");
      return;
    }
    move_group_interface_.clearPoseTargets();
    move_group_interface_.setStartState(*state);
    move_group_interface_.setPlanningPipelineId("pilz_industrial_motion_planner");
    move_group_interface_.setPlannerId("PTP");
    move_group_interface_.setMaxVelocityScalingFactor(velocity_);
    move_group_interface_.setMaxAccelerationScalingFactor(acceleration_);
    move_group_interface_.setPlanningTime(1.0);
    if (!move_group_interface_.setJointValueTarget(best)) {
      RCLCPP_WARN(logger_, "Local IK violates joint bounds; no motion");
      return;
    }
    MoveGroupInterface::Plan plan;
    const auto result = move_group_interface_.plan(plan);
    if (!result) {
      RCLCPP_WARN(logger_, "Bounded IK exists, but local PTP path failed (code=%d); no motion", result.val);
      return;
    }
    executeChecked(plan.trajectory, state, target_p, target_q, "Local PTP recovery");
  }

  std::shared_ptr<TeleopGate> gate_;
  std::mutex pending_mutex_;
  std::optional<std::pair<geometry_msgs::msg::Pose::SharedPtr, std::uint64_t>> pending_;
  rclcpp::TimerBase::SharedPtr target_timer_;
  rclcpp::Publisher<moveit_msgs::msg::DisplayTrajectory>::SharedPtr trajectory_preview_pub_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Logger logger_;
  MoveGroupInterface move_group_interface_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr target_sub_;
  rclcpp::Client<Cartesian>::SharedPtr cartesian_client_;
  rclcpp::Client<moveit_msgs::srv::GetPositionIK>::SharedPtr ik_client_;
  bool enable_ptp_;
  std::string frame_, link_;
  double translation_step_, rotation_step_, max_translation_, max_rotation_;
  double velocity_, acceleration_;
  MotionLimits limits_;
};
// Single-joint planner: no pose IK is needed for this 1-DOF group.
// Reject non-monotonic paths, and keep full-robot collision checking enabled.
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
    mode_service_ = node_->create_service<std_srvs::srv::SetBool>(
      "/teleop/j0_mode", [this](const std_srvs::srv::SetBool::Request::SharedPtr req,
        std_srvs::srv::SetBool::Response::SharedPtr res) {
        std::unique_lock<std::mutex> motion(gate_->motion, std::try_to_lock);
        if (!motion.owns_lock()) {
          res->message = "Motion busy; wait for completion and retry mode switch";
          return;
        }
        gate_->j0_mode.store(req->data);
        ++gate_->epoch;
        res->success = true;
        res->message = req->data ? "J0 mode: arm teleop paused" : "Arm mode: re-sync phone reference";
        publishMode();
        RCLCPP_INFO(node_->get_logger(), "%s", res->message.c_str());
      });
    target_sub_ = node_->create_subscription<std_msgs::msg::Float64>(
      "/j0/target_angle", rclcpp::QoS(1), [this](std_msgs::msg::Float64::SharedPtr msg) {
        const auto epoch = gate_->epoch.load();
        if (!gate_->j0_mode.load()) {return;}
        std::lock_guard<std::mutex> lock(pending_mutex_);
        pending_ = std::make_pair(msg->data, epoch);
      });
    motion_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    timer_ = node_->create_wall_timer(std::chrono::milliseconds(20), [this]() {
      std::unique_lock<std::mutex> motion(gate_->motion, std::try_to_lock);
      if (!motion.owns_lock()) {return;}
      std::optional<std::pair<double, std::uint64_t>> target;
      {
        std::lock_guard<std::mutex> lock(pending_mutex_);
        target.swap(pending_);
      }
      if (target && gate_->j0_mode.load() && target->second == gate_->epoch.load()) {
        execute(target->first);
      }
    }, motion_group_);
    RCLCPP_INFO(node_->get_logger(),
      "J0 ready: /j0/target_angle in radians; mode service /teleop/j0_mode; "
      "range +/-30 deg, max command 10 deg, collision-checked 1-DOF joint path at scaling 0.15");
  }

  rclcpp::Node::SharedPtr get_node() const {return node_;}

private:
  void publishMode()
  {
    std_msgs::msg::Bool msg;
    msg.data = gate_->j0_mode.load();
    mode_pub_->publish(msg);
  }

  void execute(double angle)
  {
    const auto logger = node_->get_logger();
    constexpr double range = M_PI / 6.0;
    constexpr double max_delta = M_PI / 18.0;
    if (!std::isfinite(angle) || std::abs(angle) > range + 1e-9) {
      RCLCPP_WARN(logger, "J0 target rejected: allowed range +/-30 deg; no motion");
      return;
    }
    auto state = move_group_.getCurrentState(1.0);
    if (!state) {
      RCLCPP_WARN(logger, "J0 state unavailable; no motion");
      return;
    }
    const double initial = state->getVariablePosition("J0");
    if (std::abs(angle - initial) > max_delta + 1e-9) {
      RCLCPP_WARN(logger, "J0 target rejected: more than 10 deg from actual angle; no motion");
      return;
    }
    if (std::abs(angle - initial) < 1e-5) {return;}
    move_group_.setStartState(*state);
    move_group_.setPlanningPipelineId("ompl");
    move_group_.setPlannerId("RRTConnect");
    move_group_.setPlanningTime(1.0);
    move_group_.setGoalJointTolerance(1e-6);
    move_group_.setMaxVelocityScalingFactor(0.15);
    move_group_.setMaxAccelerationScalingFactor(0.15);
    if (!move_group_.setJointValueTarget(std::map<std::string, double>{{"J0", angle}})) {
      RCLCPP_WARN(logger, "J0 target violates joint bounds; no motion");
      return;
    }
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    if (!move_group_.plan(plan)) {
      RCLCPP_WARN(logger, "J0 collision/path planning failed; no motion");
      return;
    }
    MotionLimits limits;
    limits.max_step = 0.10;
    // With one DOF any detour is unnecessary. A path longer than the raw
    // start-to-goal difference is rejected, not used to go around a collision.
    limits.max_excursion = std::abs(angle - initial) + 1e-4;
    limits.max_travel = std::abs(angle - initial) + 1e-4;
    const auto & trajectory = plan.trajectory.joint_trajectory;
    const auto check = checkTrajectory(trajectory, {"J0"}, {initial}, limits);
    if (!check.ok || std::abs(trajectory.points.back().positions.front() - angle) > 1e-4) {
      RCLCPP_WARN(logger, "J0 trajectory rejected: %s (step=%.6f, excursion=%.6f, "
        "travel=%.6f rad, requested delta=%.6f); no motion", check.reason.c_str(),
        check.step, check.excursion, check.travel, std::abs(angle - initial));
      return;
    }
    const auto result = move_group_.execute(plan.trajectory);
    if (result) {
      RCLCPP_INFO(logger, "J0 execution succeeded: %.2f deg", angle * 180.0 / M_PI);
    } else {
      RCLCPP_WARN(logger, "J0 execution failed (code=%d)", result.val);
    }
  }

  rclcpp::Node::SharedPtr node_;
  moveit::planning_interface::MoveGroupInterface move_group_;
  std::shared_ptr<TeleopGate> gate_;
  std::mutex pending_mutex_;
  std::optional<std::pair<double, std::uint64_t>> pending_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr mode_pub_;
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
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 6);
  executor.add_node(arm0->get_node());
  executor.add_node(arm1->get_node());
  executor.add_node(j0->get_node());
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
