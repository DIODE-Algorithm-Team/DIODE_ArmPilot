"""J0 keyboard limits and pause interlocks; no robot motion."""
import math
import threading
from unittest.mock import Mock, patch

import pytest
from diode_arm_teleop_app.ar_teleop_node import ArTeleopNode


def bridge():
    node = object.__new__(ArTeleopNode)
    from diode_arm_teleop_app.imu_calibration import ImuCalibration
    node._lock = threading.RLock()
    node._imu = ImuCalibration()
    node._phone_paused = False
    node._imu_resume_session = None
    node._phone_live_until = 0.
    node._keyboard_live_until = 0.
    node._servo_target_active = False
    node._j0_active = True
    node._j0_paused = True
    node._j0_pending = None
    node._j0_angle = 0.0
    node._j0_target = 0.0
    node._j0_stamp = 10.0
    node._j0_pub = Mock()
    node._j0_pub.get_subscription_count.return_value = 1
    node.get_logger = Mock(return_value=Mock())
    return node


def test_arrow_sends_radians_and_accumulates_target():
    node = bridge()
    with patch('diode_arm_teleop_app.ar_teleop_node.time.monotonic', return_value=10.1):
        node._kb_move_j0(1.0)
        node._kb_move_j0(1.0)
    assert node._j0_pub.publish.call_count == 2
    assert node._j0_pub.publish.call_args.args[0].data == pytest.approx(math.radians(2))
    assert node._j0_target == pytest.approx(math.radians(2))


@pytest.mark.parametrize('degrees', [31., -31., 11., -11., float('nan'), float('inf')])
def test_invalid_or_excessive_target_not_sent(degrees):
    node = bridge()
    with patch('diode_arm_teleop_app.ar_teleop_node.time.monotonic', return_value=10.1):
        node._kb_set_j0(math.radians(degrees))
    node._j0_pub.publish.assert_not_called()
    assert node._j0_target == 0.0


@pytest.mark.parametrize('state', ['inactive', 'pending', 'stale', 'missing', 'disconnected'])
def test_no_motion_without_confirmation_and_feedback(state):
    node = bridge()
    if state == 'inactive':
        node._j0_active = False
    elif state == 'pending':
        node._j0_pending = Mock()
    elif state == 'stale':
        node._j0_stamp = 0.0
    elif state == 'missing':
        node._j0_angle = None
    else:
        node._j0_pub.get_subscription_count.return_value = 0
    with patch('diode_arm_teleop_app.ar_teleop_node.time.monotonic', return_value=10.1):
        node._kb_move_j0(1.0)
    node._j0_pub.publish.assert_not_called()


def test_paused_bridge_does_not_publish_old_arm_target():
    node = bridge()
    node._latest = dict(x=0., y=0., z=1.)
    node.moveit_pub = Mock()
    node.pose_pub = Mock()
    node._publish_latest()
    node.moveit_pub.publish.assert_not_called()
    node.pose_pub.publish.assert_not_called()


def test_resume_requires_successful_tf_sync():
    node = bridge()
    response = Mock()
    response.result.return_value.success = True
    node._kb_sync_current_pose = Mock(return_value=False)
    node._kb_mode_done(response, False)
    assert node._j0_paused
    node._kb_sync_current_pose.return_value = True
    node._kb_mode_done(response, False)
    assert not node._j0_paused


def test_phone_pose_stays_blocked_until_explicit_realign():
    import json
    node = bridge()
    node._phone_resume_required = True
    node._web_ref = None
    node._latest = dict(x=0., y=0., z=1., qx=0., qy=0., qz=0., qw=1., gripper=0.)
    original = dict(node._latest)
    node._seq = 0
    node.web_map = [0., 0., 0., 1.]
    node.tf_buffer = Mock()
    node.frame_id = 'base_link'
    node.robot_state_link = 'A1_J7'
    rotation = node.tf_buffer.lookup_transform.return_value.transform.rotation
    rotation.x, rotation.y, rotation.z, rotation.w = 0., 0., 0., 1.
    node.moveit_min_rotation = math.radians(1)
    data = json.dumps({'qrel': dict(x=0., y=0., z=0.1, w=0.994987437)}).encode()
    node._handle_web_pose(data)
    assert node._latest == original
    node._handle_web_pose(b'{"reset": true}')  # while J0 mode: cannot resume
    assert node._phone_resume_required
    node._j0_paused = False
    node._handle_web_pose(data)  # returning to arm mode alone: still blocked
    assert node._latest == original
    node._handle_web_pose(b'{"reset": true}')
    assert not node._phone_resume_required
    node._handle_web_pose(data)
    assert node._latest != original


def test_phone_pause_does_not_block_j0_keyboard():
    node = bridge()
    node._phone_paused = True
    with patch('diode_arm_teleop_app.ar_teleop_node.time.monotonic', return_value=10.1):
        node._kb_move_j0(1.)
    node._j0_pub.publish.assert_called_once()


def test_phone_pause_does_not_block_requesting_j0_mode():
    node = bridge()
    node._phone_paused = True
    node._j0_client = Mock()
    node._j0_client.service_is_ready.return_value = True
    with patch('diode_arm_teleop_app.ar_teleop_node.time.monotonic', return_value=10.1):
        node._kb_request_mode(True)
    node._j0_client.call_async.assert_called_once()
