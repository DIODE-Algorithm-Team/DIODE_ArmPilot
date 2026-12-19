from types import SimpleNamespace
import threading
from unittest.mock import Mock, patch
import pytest
from moveit_msgs.msg import RobotState
from diode_arm_teleop_app.semi_auto_node import SemiAutoNode
from diode_arm_teleop_app.recorded_motion import arm_names, retime
from test_recorded_motion import recording


def task():
    n = object.__new__(SemiAutoNode)
    n.arm, n.names = 'arm1', arm_names('arm1')
    n.speed = n.acceleration = .2
    n.stop_event = threading.Event()
    n.lock = threading.RLock()
    n.owned = n.executing = False
    n.gate, n.scene = object(), object()
    n.heartbeat = Mock()
    n.status = Mock()
    n.check = Mock()
    n.snapshot = Mock(return_value=dict(q=recording()['reference']))
    n.plan_approach = Mock(return_value=retime([dict(t=0., positions=[0.]*7), dict(t=.1, positions=[0.]*7)]))
    n.validate_path = Mock()
    n.execute_path = Mock()
    n.cancel_execution = Mock()
    def call(client, request, *args, **kwargs):
        if client is n.gate: return SimpleNamespace(success=True)
        return SimpleNamespace(scene=SimpleNamespace(robot_state=RobotState()))
    n.call = Mock(side_effect=call)
    return n


def test_four_stages_return_through_recorded_start_then_original_start():
    n = task(); n.cycle(recording(), True)
    calls = n.execute_path.call_args_list
    assert [c.args[0] for c in calls] == ['approach', 'playback', 'reverse_playback', 'reverse_approach']
    for previous, following in zip(calls, calls[1:]):
        assert previous.args[1][-1]['positions'] == following.args[1][0]['positions']
    assert not n.owned
    assert n.status.call_args.args[0] == 'done'
    assert n.call.call_args_list[-1].args[1].data is False


def test_preview_checks_paths_without_sending_motion():
    n = task(); n.cycle(recording(), False)
    n.execute_path.assert_not_called()
    assert n.validate_path.call_count == 2 and not n.owned
    assert n.status.call_args.args[0] == 'preview_ok'


@pytest.mark.parametrize('stop_confirmed', [True, False])
def test_failure_never_attempts_automatic_return(stop_confirmed):
    n = task()
    n.execute_path.side_effect = [None, RuntimeError('controller aborted')]
    if not stop_confirmed: n.cancel_execution.side_effect = RuntimeError('no feedback')
    n.cycle(recording(), True)
    assert [c.args[0] for c in n.execute_path.call_args_list] == ['approach', 'playback']
    assert n.stop_event.is_set()
    assert n.owned is (not stop_confirmed)
    assert n.status.call_args.args[0] == ('failed' if stop_confirmed else 'locked_fault')
    if not stop_confirmed:
        assert not any(c.args[0] is n.gate and c.args[1].data is False for c in n.call.call_args_list)


def test_zero_distance_approach_is_a_stationary_path_without_planner():
    n = task()
    n.call = Mock(side_effect=AssertionError('no planner call expected'))
    path = SemiAutoNode.plan_approach(n, recording()['reference'], [0.]*7)
    assert len(path) >= 2
    assert all(point['positions'] == [0.]*7 for point in path)
    assert path[0]['t'] == 0. and path[-1]['t'] > 0.
    n.call.assert_not_called()


def test_execute_rejects_recording_with_no_joint_motion(tmp_path):
    import json
    n = object.__new__(SemiAutoNode)
    n.arm, n.names = 'arm1', arm_names('arm1')
    n.path = tmp_path/'static.json'
    from test_recorded_motion import recording
    data = recording()
    data['points'] = [dict(t=0., positions=[0.]*7), dict(t=.1, positions=[0.]*7)]
    n.path.write_text(json.dumps(data))
    n.lock = threading.RLock(); n.owned = False; n.worker = None; n.recording = None
    response = SimpleNamespace(success=False, message='')
    n.start_worker(True, response)
    assert not response.success and '没有检测到关节运动' in response.message
    assert n.worker is None


def test_static_recording_is_rejected_on_stop_and_preserves_file(tmp_path):
    n = object.__new__(SemiAutoNode)
    n.lock = threading.RLock()
    n.arm, n.names, n.record_source = 'arm1', arm_names('arm1'), 'servo_command'
    n.owned, n.worker = False, None
    n.path = tmp_path/'static.json'
    n.path.write_text('previous recording')
    n.feedback = recording()['reference']
    n.snapshot = Mock(return_value=dict(q=recording()['reference'], stamp=1))
    n.check_frozen = Mock()
    n.status = Mock()
    n.recording = dict(version=1, arm='arm1', joint_names=list(n.names), source='servo_command',
                       reference=recording()['reference'],
                       points=[dict(t=0., positions=[0.]*7), dict(t=.1, positions=[0.]*7)],
                       _start=0, _last=0, _start_wall=1000.)
    response = SimpleNamespace(success=False, message='')
    with patch('diode_arm_teleop_app.semi_auto_node.time.monotonic', return_value=1000.):
        n.record_stop(None, response)
    assert not response.success and '没有检测到关节运动' in response.message
    assert n.path.read_text() == 'previous recording'
    assert n.recording is None  # state released immediately for a new recording
    assert any(c.args[0] == 'record_failed' for c in n.status.call_args_list)
    n.command_path = None
    retry = SimpleNamespace(success=False, message='')
    n.record_start(None, retry)
    assert retry.success and n.recording is not None


def test_busy_messages_distinguish_recording_from_replay():
    n = object.__new__(SemiAutoNode)
    n.lock = threading.RLock()
    n.recording, n.owned, n.worker = None, False, None
    n.recording = dict(points=[])
    assert '按 6' in n.busy_reason()
    n.recording = None
    n.owned = True
    assert '按 8' in n.busy_reason()
    n.owned = False
    assert '锁定' in n.busy_reason()


def test_execution_requires_explicit_enable():
    n = task(); n.execute_enabled = False
    n.start_worker = Mock()
    response = n.run_task(None, SimpleNamespace(success=False, message=''))
    assert not response.success
    n.start_worker.assert_not_called()


def test_phone_replay_executes_once_without_reverse_return():
    n = task(); n.cycle(recording(), True, return_to_start=False)
    assert [c.args[0] for c in n.execute_path.call_args_list] == ['approach', 'playback']
    assert n.status.call_args.args[0] == 'done' and not n.owned
    assert '不会自动重复' in n.status.call_args.args[1]


def test_phone_replay_requires_explicit_enable():
    n = task(); n.execute_enabled = False; n.start_worker = Mock()
    assert not n.replay(None, SimpleNamespace(success=False, message='')).success
    n.start_worker.assert_not_called()


def test_actual_node_records_measured_frames_and_preserves_saved_file(tmp_path):
    import time
    import json
    import rclpy
    from sensor_msgs.msg import JointState
    from diode_arm_teleop_app.serial_protocol import JOINT_NAMES
    rclpy.init(domain_id=50)
    n = SemiAutoNode(); n.path = tmp_path/'motion.json'
    def sample(delta=0.):
        msg = JointState(); msg.header.stamp = n.get_clock().now().to_msg()
        msg.name = list(JOINT_NAMES); msg.position = [0.]*17; msg.position[14] = delta
        n.on_joints(msg)
    try:
        sample(); response = n.record_start(None, SimpleNamespace(success=False, message=''))
        assert response.success
        for i in range(3):
            time.sleep(.01); sample(.001*i); n.tick()
        count = len(n.recording['points']); n.tick()
        assert len(n.recording['points']) == count  # no invented measurements
        assert n.record_stop(None, SimpleNamespace(success=False, message='')).success
        original = n.path.read_bytes(); data = json.loads(original)
        assert data['points'][-1]['positions'][-1] == .002
        assert n.saved['samples'] == count
        sample(); assert n.record_start(None, SimpleNamespace(success=False, message='')).success
        n.stop(None, SimpleNamespace(success=False, message=''))
        assert n.path.read_bytes() == original
        n.refresh_saved(); assert n.saved['samples'] == count
        sample(); assert n.record_start(None, SimpleNamespace(success=False, message='')).success
        time.sleep(.22); n.tick()
        assert n.recording is None and n.phase == 'record_failed'
        assert n.path.read_bytes() == original
    finally:
        n.destroy_node(); rclpy.shutdown()


def test_repeated_scene_snapshots_and_header_churn_do_not_trip_scene_epoch():
    from moveit_msgs.msg import PlanningScene
    n = object.__new__(SemiAutoNode); n.scene_epoch = 0; n.scene_signature = None; n.lock = threading.RLock()
    scene = PlanningScene(); scene.is_diff = False
    n.on_scene(scene); assert n.scene_epoch == 0
    scene.robot_state.joint_state.header.stamp.sec += 1
    n.on_scene(scene); assert n.scene_epoch == 0
    scene.world.collision_objects.append(__import__('moveit_msgs.msg', fromlist=['CollisionObject']).CollisionObject())
    scene.world.collision_objects[0].id = 'new obstacle'
    n.on_scene(scene); assert n.scene_epoch == 1
    n.on_scene(scene); assert n.scene_epoch == 1


def command_node():
    n = object.__new__(SemiAutoNode)
    n.arm, n.names = 'arm1', arm_names('arm1')
    n.record_source = 'servo_command'
    n.lock = threading.RLock()
    n.owned = False
    n.command_path, n.command_stamp = None, 0
    n.get_clock = Mock()
    n.get_clock.return_value.now.return_value.nanoseconds = 10_000_000_000
    n.snapshot = Mock(return_value=dict(q=recording()['reference']))
    return n


def command(points=((0., 0.), (.2, .02))):
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    msg = JointTrajectory()
    msg.joint_names = list(arm_names('arm1'))
    msg.header.stamp.sec = 10
    for t, value in points:
        point = JointTrajectoryPoint()
        point.positions = [value]*7
        point.time_from_start.sec, point.time_from_start.nanosec = divmod(round(t*1e9), 10**9)
        msg.points.append(point)
    return msg


def test_servo_command_capture_records_timed_targets_and_interpolates():
    n = command_node()
    with patch('diode_arm_teleop_app.semi_auto_node.time.monotonic', return_value=1.):
        n.on_servo_command(command())
    assert len(n.command_path) == 2
    assert n.virtual_positions(1.1, recording()['reference']) == pytest.approx([.01]*7)
    assert n.virtual_positions(3., recording()['reference']) == [.02]*7
    assert n.snapshot()['q'] == recording()['reference']  # never fabricate feedback


def test_command_record_samples_idle_pose_and_enforces_recording_limits():
    n = command_node()
    n.command_path = [(1., [.02]*7)]
    record = dict(reference=recording()['reference'], _start_wall=1.,
                  points=[dict(t=0., positions=[.02]*7)])
    for now in (1.05, 1.1, 1.15):
        n.sample_commands(record, n.snapshot(), now)
    assert len(record['points']) == 4
    assert all(p['positions'] == [.02]*7 for p in record['points'])
    assert record['points'][-1]['t'] == pytest.approx(.15)
    with pytest.raises(RuntimeError, match='采样中断'):
        n.sample_commands(record, n.snapshot(), 2.)
    with pytest.raises(RuntimeError, match='上限'):
        n.sample_commands(record, n.snapshot(), 602.)


def test_command_record_refused_for_real_feedback_execution(tmp_path):
    import json
    n = command_node()
    n.path = tmp_path/'virtual.json'
    n.worker = None; n.recording = None; n.record_source = 'feedback'
    data = recording(); data['source'] = 'servo_command'
    n.path.write_text(json.dumps(data))
    response = n.start_worker(True, SimpleNamespace(success=False, message=''))
    assert not response.success and '仅限显式授权的 mock 模式' in response.message
    assert n.worker is None


@pytest.mark.parametrize('bad', ['arm', 'nan', 'horizon', 'expired', 'order', 'jump',
                                  'velocity', 'future_stamp', 'reordered_stamp', 'feedback_mode', 'owned'])
def test_command_source_ignores_invalid_or_unwanted_trajectories(bad):
    n = command_node(); msg = command()
    if bad == 'arm': msg.joint_names = list(arm_names('arm0'))
    if bad == 'nan': msg.points[-1].positions[0] = float('nan')
    if bad == 'horizon': msg.points[-1].time_from_start.sec = 1
    if bad == 'expired': msg.header.stamp.sec = 9
    if bad == 'order': msg.points.reverse()
    if bad == 'jump': msg.points[-1].positions[0] = .3
    if bad == 'velocity': msg.points[-1].velocities = [float('nan')]*7
    if bad == 'future_stamp': msg.header.stamp.sec = 11
    if bad == 'reordered_stamp': n.command_stamp = 10_000_000_000
    if bad == 'feedback_mode': n.record_source = 'feedback'
    if bad == 'owned': n.owned = True
    n.on_servo_command(msg)
    assert n.command_path is None


def test_command_record_starts_from_existing_virtual_pose(tmp_path):
    import time
    n = command_node()
    n.command_path = [(time.monotonic()-1., [.02]*7)]
    n.worker = None; n.recording = None; n.status = Mock()
    n.snapshot.return_value.update(stamp=123)
    response = n.record_start(None, SimpleNamespace(success=False, message=''))
    assert response.success
    assert n.recording['reference']['A2_J1'] == .02
    assert n.recording['points'][0]['positions'] == [.02]*7
    assert n.recording['source'] == 'servo_command'


def test_command_replay_needs_explicit_mock_authorization(tmp_path):
    import json
    n = command_node()
    n.path = tmp_path/'virtual.json'; n.record_source = 'servo_command'
    n.allow_command_replay = False; n.worker = None; n.recording = None
    data = recording(); data['source'] = 'servo_command'
    data['points'][1]['positions'] = [.01]*7; data['points'][2]['positions'] = [.02]*7
    n.path.write_text(json.dumps(data))
    response = n.start_worker(True, SimpleNamespace(success=False, message=''))
    assert not response.success and '显式授权的 mock 模式' in response.message
    n.allow_command_replay = True
    n.stop_event = threading.Event()
    n.snapshot = Mock(return_value=dict(q=data['reference']))
    n.cycle = Mock()
    response = n.start_worker(True, SimpleNamespace(success=False, message=''))
    assert response.success
    n.worker.join(timeout=1)
    n.cycle.assert_called_once()
