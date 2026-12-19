"""Persistent IMU history, default selection, and heading-reset-safe reuse."""
import json
import math
import random
from unittest.mock import patch

import pytest

from diode_arm_teleop_app.imu_calibration import ImuCalibration, angle, inverse, multiply, quaternion
from diode_arm_teleop_app.imu_profiles import CalibrationProfiles
from test_imu_calibration import SESSION, axis_q, bridge, calibrated

METRICS = dict(front_degrees=90., down_degrees=90., axis_separation_degrees=90.)
IDENTITY = [0., 0., 0., 1.]


def save(store, hand='right', name='test'):
    return store.save(hand, IDENTITY, IDENTITY, METRICS, name)


def review_node(path, hand='right'):
    n = bridge()
    n._imu_profiles = CalibrationProfiles(path)
    n._imu = calibrated(axis_q([1, 2, 3], 72), axis_q([2, -1, 1], 53), hand)
    n._imu.phase, n._imu.mapping, n._imu.active_session = 'review', None, None
    return n


def test_separate_three_entry_rings_and_default_survive_restart(tmp_path):
    path = tmp_path/'settings'/'imu.json'
    store = CalibrationProfiles(path)
    left = [save(store, 'left', 'left-'+str(i)) for i in range(3)]
    right = [save(store, 'right', 'right-'+str(i)) for i in range(4)]
    reloaded = CalibrationProfiles(path)
    rows = reloaded.status()['records']
    assert [r['id'] for r in rows['left']] == [r['id'] for r in reversed(left)]
    assert [r['id'] for r in rows['right']] == [r['id'] for r in reversed(right[1:])]
    assert reloaded.default()['id'] == right[-1]['id']
    with pytest.raises(ValueError, match='已不存在'):
        reloaded.get(right[0]['id'])
    assert path.stat().st_mode & 0o777 == 0o600
    assert not list(path.parent.glob('.imu-*.tmp'))


def test_selecting_older_entry_changes_default_without_adding_records(tmp_path):
    path = tmp_path/'imu.json'
    store = CalibrationProfiles(path)
    right = [save(store, name=str(i)) for i in range(3)]
    left = save(store, 'left')
    store.select(right[1]['id'])
    restored = CalibrationProfiles(path)
    assert restored.default()['id'] == right[1]['id']
    assert len(restored.status()['records']['right']) == 3
    assert restored.status()['defaults']['left'] == left['id']
    restored.select(left['id'])
    assert CalibrationProfiles(path).default()['hand'] == 'left'


def test_multiple_store_instances_merge_the_latest_file(tmp_path):
    path = tmp_path/'imu.json'
    first, second = CalibrationProfiles(path), CalibrationProfiles(path)
    one = save(first, 'left')
    two = save(second, 'right')
    status = CalibrationProfiles(path).status()
    assert status['records']['left'][0]['id'] == one['id']
    assert status['records']['right'][0]['id'] == two['id']


@pytest.mark.parametrize('raw', ['{bad json', '[]', '{"version":99}', '{"version":1,"selected_hand":"right","records":[]}'])
def test_damaged_file_is_reported_and_never_overwritten(tmp_path, raw):
    path = tmp_path/'imu.json'
    path.write_text(raw)
    store = CalibrationProfiles(path)
    assert store.status()['error'] and store.default() is None
    with pytest.raises(ValueError):
        save(store)
    assert path.read_text() == raw


def test_atomic_write_failure_preserves_old_file_and_history(tmp_path):
    path = tmp_path/'imu.json'
    store = CalibrationProfiles(path)
    old = save(store)
    before = path.read_bytes()
    with patch('diode_arm_teleop_app.imu_profiles.os.replace', side_effect=OSError('disk full')):
        with pytest.raises(ValueError, match='仅本次使用'):
            save(store, name='should fail')
    assert path.read_bytes() == before
    assert CalibrationProfiles(path).default()['id'] == old['id']
    assert not list(tmp_path.glob('.imu-*.tmp'))


def test_temporary_apply_does_not_create_or_change_history(tmp_path):
    path = tmp_path/'imu.json'
    n = review_node(path)
    result = n._handle_imu_calibration(dict(action='apply', session=SESSION, save=False))
    assert result['calibrated'] and result['profile_id'] is None
    assert not path.exists()
    store = CalibrationProfiles(path)
    old = save(store, 'left')
    before = path.read_bytes()
    n = review_node(path)
    n._handle_imu_calibration(dict(action='apply', session=SESSION, save=False))
    assert path.read_bytes() == before
    assert CalibrationProfiles(path).default()['id'] == old['id']


@pytest.mark.parametrize('hand', ['right', 'left'])
def test_save_apply_and_startup_default_never_publish_motion(tmp_path, hand):
    path = tmp_path/'imu.json'
    n = review_node(path, hand)
    result = n._handle_imu_calibration(dict(action='apply', session=SESSION, save=True, name='我的握法'))
    assert result['profile_id'] and result['profile_name'] == '我的握法'
    assert result['paused'] and not result['keyboard_blocked']
    assert result['active_session'] == SESSION and not result['needs_reference']
    fresh = bridge()
    fresh._init_imu_profiles(path)
    status = fresh._imu_status()
    assert status['profile_id'] == result['profile_id'] and status['hand'] == hand
    assert status['needs_reference'] and status['active_session'] is None
    fresh._publish_latest()
    n.moveit_pub.publish.assert_not_called()
    fresh.moveit_pub.publish.assert_not_called()


def test_failed_save_keeps_review_and_allows_temporary_use(tmp_path):
    n = review_node(tmp_path/'imu.json')
    with patch.object(n._imu_profiles, '_write', side_effect=OSError('readonly')):
        with pytest.raises(ValueError, match='仅本次使用'):
            n._handle_imu_calibration(dict(action='apply', session=SESSION, save=True))
    assert n._imu.phase == 'review' and n._imu.mapping is None
    n._handle_imu_calibration(dict(action='apply', session=SESSION, save=False))
    assert n._imu.phase == 'ready' and n._imu.profile_id is None


@pytest.mark.parametrize('hand', ['right', 'left'])
def test_phone_local_reference_cancels_heading_reset(hand):
    rng = random.Random(72)
    for _ in range(30):
        old_map = quaternion([rng.uniform(-1, 1) for _ in range(4)])
        side = quaternion([rng.uniform(-1, 1) for _ in range(4)])
        reset = axis_q([0, 0, 1], rng.uniform(-180, 180))
        c = calibrated(old_map, side, hand)
        record = CalibrationProfiles().save(hand, c.mapping, c.reference_map, c.metrics)
        loaded = ImuCalibration()
        loaded.load_profile(record)
        new_side = multiply(reset, side)
        loaded.bind_reference('new-phone-session', new_side)
        assert angle(loaded.mapping, multiply(old_map, inverse(reset))) < 1e-5
        assert loaded.active_session == 'new-phone-session' and not loaded.needs_reference


def test_saved_profile_requires_explicit_reference_then_controls_correct_base_axis(tmp_path):
    path = tmp_path/'imu.json'
    old = review_node(path)
    old._handle_imu_calibration(dict(action='apply', session=SESSION, save=True))
    n = bridge()
    n._init_imu_profiles(path)
    reset = axis_q([0, 0, 1], 123)
    new_side = multiply(reset, old._imu.origin)
    resume = dict(action='resume', session='new-phone-page', qabs=new_side, sample_age_ms=0)
    with pytest.raises(ValueError, match='侧面抬平'):
        n._handle_imu_calibration(resume)
    assert n._phone_paused and not n._imu_status()['keyboard_blocked']
    qrobot = axis_q([1, 0, 0], 53)
    q = n._fresh_imu_transform.return_value.rotation
    q.x, q.y, q.z, q.w = qrobot
    n._handle_imu_calibration(dict(resume, reference_pose=True))
    n._publish_latest()
    n.moveit_pub.publish.assert_not_called()
    mapping = n._imu.mapping
    delta = multiply(multiply(inverse(mapping), axis_q([0, 0, 1], 3)), mapping)
    absolute = multiply(delta, new_side)
    n._handle_web_pose(json.dumps(dict(session='new-phone-page', qabs=absolute, phone_epoch=n._phone_epoch)).encode())
    goal = [n._latest[k] for k in ('qx', 'qy', 'qz', 'qw')]
    assert angle(goal, multiply(axis_q([0, 0, 1], 3), qrobot)) < 1e-5


def test_profile_switch_and_reference_alignment_preserve_keyboard_target(tmp_path):
    n = bridge()
    n._imu_profiles = CalibrationProfiles(tmp_path/'imu.json')
    old = save(n._imu_profiles, 'left')
    with patch('diode_arm_teleop_app.ar_teleop_node.time.monotonic', return_value=10.):
        n._kb_move(.02)
        status = n._handle_imu_calibration(dict(action='use_profile', session=SESSION, profile_id=old['id']))
        assert status['paused'] and not status['keyboard_blocked']
        n._handle_imu_calibration(dict(action='resume', session=SESSION, qabs=IDENTITY,
                                       sample_age_ms=0, reference_pose=True))
        assert n._kb_pos[0] == pytest.approx(.52) and n._latest['x'] == pytest.approx(.52)
        assert n._keyboard_live_until == 11.
        n._publish_latest()
    n.moveit_pub.publish.assert_called_once()
    assert n.moveit_pub.publish.call_args.args[0].position.x == pytest.approx(.52)


def test_cancelling_new_calibration_restores_saved_hand_and_mapping():
    c = calibrated(IDENTITY, IDENTITY, 'right')
    record = CalibrationProfiles().save('right', c.mapping, c.reference_map, c.metrics)
    c.load_profile(record)
    c.start(SESSION, 'left')
    c.cancel(SESSION)
    assert c.profile_id == record['id'] and c.hand == 'right'
    assert c.metrics == METRICS


def test_disabling_current_mapping_keeps_history_and_next_default(tmp_path):
    n = bridge()
    n._imu_profiles = CalibrationProfiles(tmp_path/'imu.json')
    row = save(n._imu_profiles)
    n._handle_imu_calibration(dict(action='use_profile', session=SESSION, profile_id=row['id']))
    n._handle_imu_calibration(dict(action='clear', session=SESSION))
    assert n._imu.mapping is None
    assert n._imu_profiles.default()['id'] == row['id']
    assert len(n._imu_profiles.status()['records']['right']) == 1


def test_old_phone_packet_cannot_use_newly_selected_profile(tmp_path):
    n = bridge()
    n._imu_profiles = CalibrationProfiles(tmp_path/'imu.json')
    first = save(n._imu_profiles, name='first')
    second = save(n._imu_profiles, name='second')
    def select_and_resume(row):
        n._handle_imu_calibration(dict(action='use_profile', session=SESSION, profile_id=row['id']))
        n._handle_imu_calibration(dict(action='resume', session=SESSION, qabs=IDENTITY,
                                       sample_age_ms=0, reference_pose=True))
    select_and_resume(first)
    old_epoch = n._phone_epoch
    select_and_resume(second)
    assert n._phone_epoch != old_epoch
    before = dict(n._latest)
    pose = dict(session=SESSION, qabs=axis_q([0, 0, 1], 3), phone_epoch=old_epoch)
    n._handle_web_pose(json.dumps(pose).encode())
    assert n._latest == before
    pose['phone_epoch'] = n._phone_epoch
    n._handle_web_pose(json.dumps(pose).encode())
    assert n._latest != before
