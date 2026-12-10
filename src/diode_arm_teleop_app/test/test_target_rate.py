"""Bridge timing regressions; no ROS graph or robot motion required."""
import math
from unittest.mock import Mock, patch

from diode_arm_teleop_app.ar_teleop_node import ArTeleopNode


def bridge():
    node = object.__new__(ArTeleopNode)
    node.moveit_settle_time = 0.0
    node.moveit_rate = 5.0
    node.moveit_min_translation = 0.005
    node.moveit_min_rotation = math.radians(1)
    node._cmd_change_time = 10.0
    node._last_moveit_time = 9.8
    node._last_moveit_cmd = command(0)
    node.moveit_pub = Mock()
    node.moveit_pub.get_subscription_count.return_value = 1
    node.get_logger = Mock(return_value=Mock())
    return node


def command(degrees):
    return dict(x=0., y=0., z=1.4, qx=math.sin(math.radians(degrees)/2),
                qy=0., qz=0., qw=math.cos(math.radians(degrees)/2))


def test_continuous_input_does_not_need_to_settle():
    node = bridge()
    with patch('diode_arm_teleop_app.ar_teleop_node.time.monotonic', return_value=10.01):
        assert node._moveit_target_due(command(2))
        assert not node._moveit_target_due(command(4))
    with patch('diode_arm_teleop_app.ar_teleop_node.time.monotonic', return_value=10.22):
        node._cmd_change_time = 10.22  # input changed this instant
        assert node._moveit_target_due(command(4))


def test_unchanged_pose_does_not_keep_sending():
    node = bridge()
    with patch('diode_arm_teleop_app.ar_teleop_node.time.monotonic', return_value=11.):
        assert not node._moveit_target_due(command(0.5))
        assert node._moveit_target_due(command(2))
    with patch('diode_arm_teleop_app.ar_teleop_node.time.monotonic', return_value=12.):
        assert not node._moveit_target_due(command(2))


def test_disconnection_does_not_consume_target():
    node = bridge()
    node.moveit_pub.get_subscription_count.return_value = 0
    with patch('diode_arm_teleop_app.ar_teleop_node.time.monotonic', return_value=11.):
        assert not node._moveit_target_due(command(2))
        assert node._last_moveit_time == 9.8
        node.moveit_pub.get_subscription_count.return_value = 1
        assert node._moveit_target_due(command(2))


def test_explicit_legacy_settle_setting_still_works():
    node = bridge()
    node.moveit_settle_time = 0.4
    with patch('diode_arm_teleop_app.ar_teleop_node.time.monotonic', return_value=10.2):
        assert not node._moveit_target_due(command(2))
    with patch('diode_arm_teleop_app.ar_teleop_node.time.monotonic', return_value=10.5):
        assert node._moveit_target_due(command(2))
