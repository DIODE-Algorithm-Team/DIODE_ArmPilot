from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_rsp_launch


def generate_launch_description():
    defaults = {"hardware_plugin": "mock_components/GenericSystem", "serial_port": "/dev/ttyUSB0",
                "serial_baud": "460800", "enable_commands": "false"}
    moveit_config = (MoveItConfigsBuilder("dual_arm_native_assembly", package_name="robot_moveit_config")
        .robot_description(mappings={name: LaunchConfiguration(name) for name in defaults})
        .to_moveit_configs())
    ld = generate_rsp_launch(moveit_config)
    for name, value in reversed(list(defaults.items())):
        ld.entities.insert(0, DeclareLaunchArgument(name, default_value=value))
    return ld
