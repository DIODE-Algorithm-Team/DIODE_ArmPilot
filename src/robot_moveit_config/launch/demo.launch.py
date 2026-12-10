import sys

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launch_utils import DeclareBooleanLaunchArg

# 在独立进程里等 move_group 真正能应答 /get_planning_scene 之后再启动 RViz 和执行节点。
# 直接同时启动时，move_group 还在加载碰撞网格（本机器人约 100s），
# RViz 的 MotionPlanning 显示初始化会失败，并且交互标记（规划球）之后不会自动补建。
WAIT_FOR_MOVE_GROUP = r"""
import rclpy
from rclpy.node import Node
from moveit_msgs.srv import GetPlanningScene

rclpy.init()
node = Node("wait_for_move_group")
client = node.create_client(GetPlanningScene, "/get_planning_scene")
attempt = 0
ready = False
while rclpy.ok() and not ready:
    attempt += 1
    if client.wait_for_service(timeout_sec=2.0):
        future = client.call_async(GetPlanningScene.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)
        if future.done() and future.result() is not None:
            ready = True
    if not ready and attempt % 5 == 0:
        node.get_logger().info("waiting for move_group to answer /get_planning_scene ...")
node.get_logger().info("move_group is ready, starting RViz and hello_moveit")
rclpy.shutdown()
"""


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("dual_arm_native_assembly", package_name="robot_moveit_config")
        .to_moveit_configs()
    )
    launch_package_path = moveit_config.package_path

    ld = LaunchDescription()
    ld.add_action(
        DeclareBooleanLaunchArg(
            "db", default_value=False, description="By default, we do not start a database (it can be large)"
        )
    )
    ld.add_action(
        DeclareBooleanLaunchArg("debug", default_value=False, description="By default, we are not in debug mode")
    )
    ld.add_action(DeclareBooleanLaunchArg("use_rviz", default_value=True))
    for name in ("teleop_velocity_scaling", "teleop_acceleration_scaling"):
        ld.add_action(DeclareLaunchArgument(
            name, default_value="0.8", description="Teleop scaling within joint limits, (0, 1]"))
    ld.add_action(
        DeclareBooleanLaunchArg(
            "use_hello_moveit",
            default_value=True,
            description="Start the pose-to-plan executor with the simulation",
        )
    )

    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_package_path / "launch/static_virtual_joint_tfs.launch.py"))
        )
    )
    ld.add_action(
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(launch_package_path / "launch/rsp.launch.py")))
    )
    ld.add_action(
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(launch_package_path / "launch/move_group.launch.py")))
    )

    # Fake joint driver
    ld.add_action(
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[str(moveit_config.package_path / "config/ros2_controllers.yaml")],
            remappings=[("/controller_manager/robot_description", "/robot_description")],
        )
    )
    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_package_path / "launch/spawn_controllers.launch.py"))
        )
    )
    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_package_path / "launch/warehouse_db.launch.py")),
            condition=IfCondition(LaunchConfiguration("db")),
        )
    )

    # RViz 和 hello_moveit 都等到 move_group 就绪后再启动
    wait_for_move_group = ExecuteProcess(
        cmd=[sys.executable, "-c", WAIT_FOR_MOVE_GROUP],
        name="wait_for_move_group",
        output="screen",
        condition=IfCondition(
            PythonExpression(
                [
                    "'", LaunchConfiguration("use_rviz"), "'.lower() == 'true' or '",
                    LaunchConfiguration("use_hello_moveit"), "'.lower() == 'true'",
                ]
            )
        ),
    )
    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(launch_package_path / "launch/moveit_rviz.launch.py")),
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )
    hello_moveit = Node(
        package="robot_moveit_core",
        executable="hello_moveit",
        output="screen",
        parameters=[moveit_config.to_dict(), {
            "teleop_velocity_scaling": ParameterValue(
                LaunchConfiguration("teleop_velocity_scaling"), value_type=float),
            "teleop_acceleration_scaling": ParameterValue(
                LaunchConfiguration("teleop_acceleration_scaling"), value_type=float),
        }],
        condition=IfCondition(LaunchConfiguration("use_hello_moveit")),
    )

    ld.add_action(wait_for_move_group)
    ld.add_action(
        RegisterEventHandler(
            OnProcessExit(
                target_action=wait_for_move_group,
                on_exit=[rviz, hello_moveit],
            )
        )
    )

    return ld
