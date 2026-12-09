// Small-step Cartesian teleoperation. Global obstacle-avoiding planning belongs
// in RViz, not in the fallback path of a continuous phone input stream.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <future>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <moveit_msgs/srv/get_cartesian_path.hpp>
#include <moveit_msgs/srv/get_position_ik.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>

#include "robot_moveit_core/trajectory_guard.hpp"

namespace robot_moveit_core
{
class ArmMoveitNode
{
public:
  using MoveGroupInterface = moveit::planning_interface::MoveGroupInterface;
  using Cartesian = moveit_msgs::srv::GetCartesianPath;

  ArmMoveitNode(
    const std::string & node_name, const std::string & planning_group,
    const std::string & target_topic)
  : node_(std::make_shared<rclcpp::Node>(
      node_name, rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true))),
    logger_(node_->get_logger()), move_group_interface_(node_, planning_group)
  {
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
    velocity_ = positive("teleop_velocity_scaling", 0.5);
    acceleration_ = positive("teleop_acceleration_scaling", 0.5);
    if (velocity_ > 1.0 || acceleration_ > 1.0) {
      throw std::runtime_error("teleop scaling factors must be in (0, 1]");
    }
    // The subscription has its own group. State-monitor and service callbacks
    // remain runnable while this callback waits for planning/execution.
    callback_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions options;
    options.callback_group = callback_group_;
    cartesian_client_ = node_->create_client<Cartesian>("/compute_cartesian_path");
    ik_client_ = node_->create_client<moveit_msgs::srv::GetPositionIK>("/compute_ik");
    enable_ptp_ = parameter<bool>("enable_local_ptp_recovery", true);
    target_sub_ = node_->create_subscription<geometry_msgs::msg::Pose>(
      topic, rclcpp::QoS(1),
      std::bind(&ArmMoveitNode::onTargetPose, this, std::placeholders::_1), options);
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
    RCLCPP_INFO(logger_, "%s path accepted; executing...", method);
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
}  // namespace robot_moveit_core

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto arm0 = std::make_shared<robot_moveit_core::ArmMoveitNode>(
    "hello_moveit_arm0", "arm0", "arm0/targetpose");
  auto arm1 = std::make_shared<robot_moveit_core::ArmMoveitNode>(
    "hello_moveit_arm1", "arm1", "arm1/targetpose");
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(arm0->get_node());
  executor.add_node(arm1->get_node());
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
