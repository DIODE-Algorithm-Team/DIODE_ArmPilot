"""Explicit serial hardware launch. Read-only unless enable_commands:=true."""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    defaults = {'serial_port': '/dev/ttyUSB0', 'serial_baud': '460800',
                'enable_commands': 'false', 'use_rviz': 'true', 'use_hello_moveit': 'true'}
    arguments = {name: LaunchConfiguration(name) for name in defaults}
    arguments['hardware_plugin'] = 'diode_arm_hardware/SerialSystem'
    path = get_package_share_directory('robot_moveit_config')+'/launch/demo.launch.py'
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()] + [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=arguments.items())])
