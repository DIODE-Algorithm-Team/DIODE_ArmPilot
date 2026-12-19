from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = {'arm': 'arm1', 'recording_file': '', 'record_source': 'feedback', 'allow_command_replay': 'false',
                'execute_enabled': 'false', 'speed': '0.2', 'acceleration': '0.2'}
    parameters = {name: ParameterValue(LaunchConfiguration(name), value_type=
        bool if name in ('execute_enabled', 'allow_command_replay') else
        float if name in ('speed', 'acceleration') else str)
        for name in defaults}
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()] + [
        Node(package='diode_arm_teleop_app', executable='semi_auto_node', output='screen', parameters=[parameters])])
