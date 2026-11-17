// ros2 run robot_moveit_core hello_moveit

// [WARN] hello_moveit: No kinematics plugins defined
// 不影响规划/执行。MoveGroupInterface 的 IK 是发请求给 move_group 算的，节点本地不需要运动学插件。

#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>

namespace robot_moveit_core
{

class ArmMoveitNode
{
public:
  using MoveGroupInterface = moveit::planning_interface::MoveGroupInterface;

  ArmMoveitNode(
    const std::string & node_name,
    const std::string & planning_group,
    const std::string & target_topic)
  : node_(std::make_shared<rclcpp::Node>(
      node_name,
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true))),
    logger_(node_->get_logger()),
    move_group_interface_(node_, planning_group)
  {
    // 用构造参数 target_topic 作为默认值，可被 ROS 参数 target_pose_topic 覆盖
    const auto resolved_topic = node_->get_parameter_or<std::string>(
      "target_pose_topic", target_topic);

    callback_group_ = node_->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive);

    rclcpp::SubscriptionOptions sub_options;
    sub_options.callback_group = callback_group_;

    target_sub_ = node_->create_subscription<geometry_msgs::msg::Pose>(
      resolved_topic,
      rclcpp::QoS(10),
      std::bind(&ArmMoveitNode::onTargetPose, this, std::placeholders::_1),
      sub_options);

    RCLCPP_INFO(
      logger_,
      "Listening for target poses on '%s' (planning group: '%s')",
      resolved_topic.c_str(),
      move_group_interface_.getName().c_str());
  }

  rclcpp::Node::SharedPtr get_node() const { return node_; }

private:
  void onTargetPose(const geometry_msgs::msg::Pose::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);

    RCLCPP_INFO(
      logger_,
      "Received target pose: position=(%.3f, %.3f, %.3f), orientation=(%.3f, %.3f, %.3f, %.3f)",
      msg->position.x, msg->position.y, msg->position.z,
      msg->orientation.x, msg->orientation.y, msg->orientation.z, msg->orientation.w);

    if (!planAndExecute(*msg)) {
      RCLCPP_ERROR(logger_, "Failed to plan or execute to the target pose");
    }
  }

  bool planAndExecute(const geometry_msgs::msg::Pose & target_pose)
  {
    move_group_interface_.setStartStateToCurrentState();
    move_group_interface_.setPoseTarget(target_pose);

    MoveGroupInterface::Plan plan;
    const bool planned = static_cast<bool>(move_group_interface_.plan(plan));
    if (!planned) {
      RCLCPP_ERROR(logger_, "Planning failed.");
      return false;
    }

    RCLCPP_INFO(logger_, "Planning succeeded; executing...");
    if (!move_group_interface_.execute(plan)) {
      RCLCPP_ERROR(logger_, "Execution failed.");
      return false;
    }

    RCLCPP_INFO(logger_, "Execution succeeded.");
    return true;
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Logger logger_;
  MoveGroupInterface move_group_interface_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr target_sub_;
  std::mutex mutex_;
};

}  // namespace robot_moveit_core

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  auto arm0 = std::make_shared<robot_moveit_core::ArmMoveitNode>(
    "hello_moveit_arm0", "arm0", "arm0/targetpose");
  auto arm1 = std::make_shared<robot_moveit_core::ArmMoveitNode>(
    "hello_moveit_arm1", "arm1", "arm1/targetpose");

  rclcpp::executors::MultiThreadedExecutor executor(
    rclcpp::ExecutorOptions(), /*number_of_threads=*/4);
  executor.add_node(arm0->get_node());
  executor.add_node(arm1->get_node());
  executor.spin();

  rclcpp::shutdown();
  return 0;
}