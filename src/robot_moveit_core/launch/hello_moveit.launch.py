from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    # 先把 move_group 那套参数（robot_description / semantic / kinematics ...）
    # 全部加载进来，否则节点会退化为从 /robot_description topic 取模型，
    # 并且报 "No kinematics plugins defined. Fill and load kinematics.yaml!"
    moveit_config = (
        MoveItConfigsBuilder("dual_arm_native_assembly", package_name="robot_moveit_config")
        .to_moveit_configs()
    )

    return LaunchDescription(
        [
            Node(
                package="robot_moveit_core",
                executable="hello_moveit",
                output="screen",
                parameters=[moveit_config.to_dict()],
            )
        ]
    )
