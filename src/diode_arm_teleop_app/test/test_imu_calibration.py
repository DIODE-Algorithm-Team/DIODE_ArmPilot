"""IMU calibration math and bridge interlocks; no robot motion."""
import json
import math
import random
import threading
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest

from diode_arm_teleop_app.imu_calibration import (
    ImuCalibration, angle, inverse, multiply, quaternion, rotate, stable_pose,
)
from diode_arm_teleop_app.ar_teleop_node import ArTeleopNode

SESSION = 'phone-test-session'


def axis_q(axis, degrees):
    h = math.radians(degrees)/2
    n = math.hypot(*axis)
    return [v/n*math.sin(h) for v in axis]+[math.cos(h)]


def batch(q):
    # Cover quaternion sign ambiguity, not just identical positive samples.
    return [q, [-v for v in q]]*10


def calibrated(mapping, origin, hand='right'):
    c = ImuCalibration()
    c.start(SESSION, hand)
    c.capture(SESSION, batch(origin), 5)
    front_axis = [0, 0, 1 if hand == 'right' else -1]
    inward = multiply(multiply(inverse(mapping), axis_q(front_axis, 90)), mapping)
    lower = multiply(multiply(inverse(mapping), axis_q([-1, 0, 0], 90)), mapping)
    front = multiply(inward, origin)
    c.capture(SESSION, batch(front), 5)
    assert c.phase == 'down'  # No return-to-origin capture between the gestures.
    down = multiply(lower, front)
    assert angle(origin, down) == pytest.approx(120)
    c.capture(SESSION, batch(down), 5)
    assert c.phase == 'review' and c.mapping is None
    c.apply(SESSION)
    return c


@pytest.mark.parametrize('hand', ['right', 'left'])
def test_arbitrary_phone_frames_and_nonidentity_start(hand):
    rng = random.Random(12)
    for _ in range(40):
        mapping = quaternion([rng.uniform(-1, 1) for _ in range(4)])
        origin = quaternion([rng.uniform(-1, 1) for _ in range(4)])
        c = calibrated(mapping, origin, hand)
        assert angle(c.mapping, mapping) < 1e-5
        assert c.metrics['axis_separation_degrees'] == pytest.approx(90)
        assert c.metrics['front_degrees'] == pytest.approx(90)
        assert c.metrics['down_degrees'] == pytest.approx(90)
        assert rotate(c.mapping, rotate(inverse(mapping), [0., 0., 1.])) == pytest.approx([0., 0., 1.])


@pytest.mark.parametrize('q', [None, [], [0, 0, 0, 0], [float('nan'), 0, 0, 1], [1e309, 0, 0, 1]])
def test_invalid_quaternions_rejected(q):
    with pytest.raises(ValueError):
        quaternion(q)


def test_single_axis_insufficient_and_unstable_stale_samples_rejected():
    c = ImuCalibration()
    c.start(SESSION)
    with pytest.raises(ValueError):
        c.apply(SESSION)
    with pytest.raises(ValueError):
        c.capture(SESSION, batch([0, 0, 0, 1]), 300)
    with pytest.raises(ValueError):
        stable_pose([[0, 0, 0, 1]]*10+[axis_q([1, 0, 0], 20)]*10)
    c.capture(SESSION, batch([0, 0, 0, 1]), 0)
    with pytest.raises(ValueError):
        c.capture(SESSION, batch(axis_q([0, 0, 1], 20)), 0)
    front = axis_q([0, 0, 1], 90)
    c.capture(SESSION, batch(front), 0)
    assert c.phase == 'down'
    with pytest.raises(ValueError):
        c.capture(SESSION, batch(front), 0)  # No lowering rotation.
    parallel_end = multiply(axis_q([0, 0, 1], 90), front)
    with pytest.raises(ValueError):
        c.capture(SESSION, batch(parallel_end), 0)  # Another inward sweep, not down.
    assert c.mapping is None and c.phase == 'down'


def bridge():
    n = object.__new__(ArTeleopNode)
    n._lock = threading.RLock()
    n._imu = ImuCalibration()
    from diode_arm_teleop_app.imu_profiles import CalibrationProfiles
    n._imu_profiles = CalibrationProfiles()
    n._phone_paused = n._j0_paused = n._phone_resume_required = False
    n._j0_pending = None
    n._imu_phone_origin = n._imu_robot_origin = n._imu_resume_session = None
    n._phone_epoch = 0
    n._phone_live_until = 0.
    n._keyboard_live_until = 0.
    n._servo_target_active = False
    n._web_ref = None
    n._seq = n._published_seq = 0
    n._last_moveit_time = n._cmd_change_time = 0.
    n.moveit_rate, n.moveit_settle_time = 5., 0.
    n.moveit_min_translation = .005
    n.teleop_mode = 'keyboard'
    n._kb_axis, n._kb_axes = 0, 'XYZ'
    n.kb_min, n.kb_max = [0., -.35, 1.05], [.65, .30, 1.75]
    n._kb_initial_quat = [0., 0., 0., 1.]
    n._last_gripper = 0.
    n._kb_pos = [.5, 0., 1.4]
    n._latest = dict(x=.5, y=0., z=1.4, qx=0., qy=0., qz=0., qw=1., gripper=0.)
    n._last_moveit_cmd = dict(n._latest)
    from builtin_interfaces.msg import Time
    n.get_clock = Mock()
    n.get_clock.return_value.now.return_value.to_msg.return_value = Time()
    n.arm, n.arm_label, n.robot_state_link = 'arm1', '右臂', 'A2_J7'
    n.moveit_topic, n.frame_id = '/arm1/targetpose', 'base_link'
    n.moveit_min_rotation = math.radians(1)
    n.get_logger = Mock(return_value=Mock())
    n.moveit_pub, n.pose_pub, n.gripper_pub, n._j0_pub = Mock(), Mock(), Mock(), Mock()
    n._fresh_imu_transform = Mock(return_value=SimpleNamespace(
        translation=SimpleNamespace(x=.5, y=0., z=1.4),
        rotation=SimpleNamespace(x=0., y=0., z=0., w=1.)))
    return n


def test_calibration_blocks_keyboard_j0_websocket_and_target_publish():
    n = bridge()
    n._handle_imu_calibration(dict(action='start', session=SESSION))
    before = dict(n._latest)
    n._kb_move(.01)
    n._kb_set_j0(.01)
    n._publish_latest()
    n._handle_web_pose(json.dumps(dict(qrel=dict(x=0., y=0., z=.1, w=.99))).encode())
    n._handle_ws_message(json.dumps(dict(position=dict(x=0, y=0, z=0, qx=0, qy=0, qz=0, qw=1))))
    n.moveit_pub.publish.assert_not_called()
    n.pose_pub.publish.assert_not_called()
    n._j0_pub.publish.assert_not_called()
    assert n._latest == before and not n._phone_live_until
    n._handle_imu_calibration(dict(action='cancel', session=SESSION))
    assert n._phone_paused  # No implicit resumption on cancel or late reset.
    n._handle_web_pose(b'{"reset":true}')
    assert n._phone_paused


def test_calibrated_yaw_is_base_frame_and_realign_is_no_motion():
    n = bridge()
    mapping = axis_q([1, 2, -1], 132)
    n._imu = calibrated(mapping, axis_q([3, 1, 2], 72))
    robot_start = axis_q([1, 0, 0], 53)
    q = n._fresh_imu_transform.return_value.rotation
    q.x, q.y, q.z, q.w = robot_start
    for origin in [axis_q([0, 1, 0], 35), axis_q([1, 1, 0], 122)]:
        n._handle_imu_calibration(dict(action='resume', session=SESSION, qabs=origin, sample_age_ms=0))
        n.moveit_pub.publish.assert_not_called()
        assert not n._phone_live_until and not n._servo_target_active
        yaw = multiply(multiply(inverse(mapping), axis_q([0, 0, 1], 90)), mapping)
        absolute = multiply(yaw, origin)
        n._handle_web_pose(json.dumps(dict(session=SESSION, qabs=absolute)).encode())
        goal = [n._latest[k] for k in ('qx', 'qy', 'qz', 'qw')]
        assert angle(goal, multiply(axis_q([0, 0, 1], 90), robot_start)) < 1e-5
    with pytest.raises(ValueError):
        n._handle_imu_calibration(dict(action='resume', session='another-phone', qabs=origin, sample_age_ms=0))
    n._handle_imu_calibration(dict(action='pause', session=SESSION))
    n._fresh_imu_transform.side_effect = RuntimeError('no TF')
    with pytest.raises(ValueError):
        n._handle_imu_calibration(dict(action='resume', session=SESSION, qabs=origin, sample_age_ms=0))
    assert n._phone_paused


@pytest.mark.parametrize('case,phase,expected', [
    ('few_samples', 'origin', '拿稳手机，再点一次记录'),
    ('stale', 'origin', '保持本页打开'),
    ('moving', 'origin', '倒数时保持不动'),
    ('front_small', 'front', '重新抬到身体侧面'),
    ('front_large', 'front', '重新抬到身体侧面'),
    ('down_small', 'down', '抬回身体正前方'),
    ('down_large', 'down', '抬回身体正前方'),
    ('parallel', 'down', '不用回到身体侧面'),
])
def test_recording_errors_explain_recovery_without_advancing(case, phase, expected):
    c = ImuCalibration()
    c.start(SESSION)
    origin = [0., 0., 0., 1.]
    front = axis_q([0, 0, 1], 90)
    if phase != 'origin':
        c.capture(SESSION, batch(origin), 0)
    if phase == 'down':
        c.capture(SESSION, batch(front), 0)
    poses, age = {
        'few_samples': ([origin]*3, 0),
        'stale': (batch(origin), 300),
        'moving': ([origin]*10+[axis_q([1, 0, 0], 20)]*10, 0),
        'front_small': (batch(axis_q([0, 0, 1], 20)), 0),
        'front_large': (batch(axis_q([0, 0, 1], 160)), 0),
        'down_small': (batch(multiply(axis_q([-1, 0, 0], 20), front)), 0),
        'down_large': (batch(multiply(axis_q([-1, 0, 0], 160), front)), 0),
        'parallel': (batch(multiply(axis_q([0, 0, 1], 90), front)), 0),
    }[case]
    with pytest.raises(ValueError) as error:
        c.capture(SESSION, poses, age)
    assert expected in str(error.value)
    assert '这一步没有记上' in str(error.value)
    assert c.phase == phase
    assert c.mapping is None and c.candidate is None


@pytest.mark.parametrize('hand,side', [('right', [1, 0, 0]), ('left', [-1, 0, 0])])
def test_anatomical_gestures_point_forward_then_down_for_both_hands(hand, side):
    inward = axis_q([0, 0, 1 if hand == 'right' else -1], 90)
    lower = axis_q([-1, 0, 0], 90)
    assert rotate(inward, side) == pytest.approx([0, 1, 0])
    assert rotate(lower, rotate(inward, side)) == pytest.approx([0, 0, -1])
    c = calibrated([0, 0, 0, 1], [0, 0, 0, 1], hand)
    assert angle(c.mapping, [0, 0, 0, 1]) < 1e-5
    assert c.status()['hand'] == hand


def test_actual_phone_hand_is_independent_of_controlled_arm():
    n = bridge()  # arm1/right robot, but the person holds the phone in their left hand.
    n._handle_imu_calibration(dict(action='start', session=SESSION, hand='left'))
    assert n._imu.hand == 'left' and n.arm == 'arm1' and n._phone_paused


def test_old_page_and_return_step_are_rejected_without_advancing():
    n = bridge()
    with pytest.raises(ValueError, match='刷新手机页面'):
        n._handle_imu_calibration(dict(action='start', session=SESSION, second_axis='x'))
    assert n._imu.phase == 'idle'
    n._handle_imu_calibration(dict(action='start', session=SESSION))
    n._imu.capture(SESSION, batch([0, 0, 0, 1]), 0)
    n._imu.capture(SESSION, batch(axis_q([0, 0, 1], 90)), 0)
    with pytest.raises(ValueError):
        n._handle_imu_calibration(dict(action='capture', session=SESSION, phase='return',
                                       samples=batch([0, 0, 0, 1]), sample_age_ms=0))
    assert n._imu.phase == 'down' and n._phone_paused


@pytest.mark.parametrize('hand', ['x', 'y', '', None])
def test_unknown_phone_hand_is_rejected(hand):
    c = ImuCalibration()
    with pytest.raises(ValueError, match='实际拿手机'):
        c.start(SESSION, hand)
    assert c.phase == 'idle'


@pytest.mark.parametrize('action', ['pause', 'cancel', 'clear', 'apply'])
def test_phone_pause_and_calibration_exit_leave_keyboard_usable(action):
    n = bridge()
    if action == 'cancel':
        n._handle_imu_calibration(dict(action='start', session=SESSION))
    elif action == 'apply':
        n._imu = calibrated([0, 0, 0, 1], [0, 0, 0, 1])
        n._imu.phase, n._imu.mapping, n._imu.active_session = 'review', None, None
    status = n._handle_imu_calibration(dict(action=action, session=SESSION))
    assert status['paused'] and not status['keyboard_blocked']
    n._publish_latest()
    n.moveit_pub.publish.assert_not_called()  # Finishing a phone action is not a motion command.
    with patch('diode_arm_teleop_app.ar_teleop_node.time.monotonic', return_value=10.):
        n._kb_move(.01)
        n._publish_latest()
    assert n._kb_pos[0] == pytest.approx(.51)
    assert n.moveit_pub.publish.call_count == 1
    assert n.moveit_pub.publish.call_args.args[0].position.x == pytest.approx(.51)
    before = dict(n._latest)
    n._handle_web_pose(json.dumps(dict(qrel=dict(x=0, y=0, z=.1, w=.99))).encode())
    n._handle_ws_message(json.dumps(dict(position=dict(x=0, y=0, z=0, qx=0, qy=0, qz=.1, qw=.99))))
    assert n._latest == before  # A paused phone cannot change the orientation.


def test_phone_pause_preserves_active_keyboard_heartbeat():
    n = bridge()
    with patch('diode_arm_teleop_app.ar_teleop_node.time.monotonic', return_value=10.):
        n._kb_move(.01)
        n._phone_live_until = 10.3
        n._publish_latest()
    with patch('diode_arm_teleop_app.ar_teleop_node.time.monotonic', return_value=10.3):
        n._handle_imu_calibration(dict(action='pause', session=SESSION))
        assert n._keyboard_live_until == 11. and n._phone_live_until == 0.
        n._publish_latest()
    assert n.moveit_pub.publish.call_count == 2
    with patch('diode_arm_teleop_app.ar_teleop_node.time.monotonic', return_value=11.1):
        n._publish_latest()
    assert n.moveit_pub.publish.call_count == 2  # No source remains live.


def test_expired_phone_does_not_expire_keyboard_or_replay_its_own_target():
    n = bridge()
    with patch('diode_arm_teleop_app.ar_teleop_node.time.monotonic', return_value=10.):
        n._kb_move(.01)
    n._phone_live_until = 10.1
    with patch('diode_arm_teleop_app.ar_teleop_node.time.monotonic', return_value=10.5):
        n._publish_latest()
    assert n.moveit_pub.publish.call_count == 1
    with patch('diode_arm_teleop_app.ar_teleop_node.time.monotonic', return_value=11.1):
        n._publish_latest()
    assert n.moveit_pub.publish.call_count == 1
    assert not n._servo_target_active


@pytest.mark.parametrize('resume_fails', [False, True])
def test_phone_realign_does_not_reset_pending_keyboard_position(resume_fails):
    n = bridge()
    with patch('diode_arm_teleop_app.ar_teleop_node.time.monotonic', return_value=10.):
        n._kb_move(.02)
        if resume_fails:
            n._fresh_imu_transform.side_effect = RuntimeError('no TF')
            with pytest.raises(ValueError):
                n._handle_imu_calibration(dict(action='resume', session=SESSION,
                                               qabs=[0, 0, 0, 1], sample_age_ms=0))
        else:
            n._handle_imu_calibration(dict(action='resume', session=SESSION,
                                           qabs=[0, 0, 0, 1], sample_age_ms=0))
        assert n._kb_pos[0] == pytest.approx(.52)
        assert n._latest['x'] == pytest.approx(.52)
        assert n._keyboard_live_until == 11.
        assert n._phone_live_until == 0.
        n._publish_latest()
    assert n.moveit_pub.publish.call_count == 1
    assert n.moveit_pub.publish.call_args.args[0].position.x == pytest.approx(.52)


def test_calibration_start_cancels_previous_keyboard_stream_until_new_key():
    n = bridge()
    with patch('diode_arm_teleop_app.ar_teleop_node.time.monotonic', return_value=10.):
        n._kb_move(.01)
        n._handle_imu_calibration(dict(action='start', session=SESSION))
        assert n._imu_status()['keyboard_block_reason'] == 'calibration'
        n._handle_imu_calibration(dict(action='cancel', session=SESSION))
        assert not n._imu_status()['keyboard_blocked']
        n._publish_latest()
        n.moveit_pub.publish.assert_not_called()
        n._kb_move(.01)
        n._publish_latest()
    n.moveit_pub.publish.assert_called_once()


def test_phone_pause_alone_does_not_publish_a_staged_phone_frame():
    n = bridge()
    n._latest['qz'], n._latest['qw'] = .1, math.sqrt(.99)
    n._seq += 1
    n._phone_live_until = 11.
    with patch('diode_arm_teleop_app.ar_teleop_node.time.monotonic', return_value=10.):
        n._handle_imu_calibration(dict(action='pause', session=SESSION))
        n._publish_latest()
    n.moveit_pub.publish.assert_not_called()
    n.pose_pub.publish.assert_not_called()
