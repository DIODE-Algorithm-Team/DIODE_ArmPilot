import copy
import math
import pytest
from diode_arm_teleop_app.recorded_motion import (
    arm_names, load_record, retime, reverse, save_record, validate_record)
from diode_arm_teleop_app.serial_protocol import JOINT_NAMES


def recording():
    return dict(version=1, arm='arm1', joint_names=list(arm_names('arm1')),
        reference=dict.fromkeys(JOINT_NAMES, 0.), points=[
            dict(t=0., positions=[0.]*7), dict(t=.1, positions=[.02]*7),
            dict(t=.2, positions=[.03]*7)])


def test_round_trip_geometry_timing_and_velocity():
    raw = recording()['points']
    points = retime(raw)
    backward = reverse(points)
    assert backward[0]['t'] == 0 and backward[-1]['t'] == points[-1]['t']
    assert backward[0]['positions'] == points[-1]['positions']
    assert backward[-1]['positions'] == points[0]['positions']
    assert all(b['t'] > a['t'] for a, b in zip(points, points[1:]))
    assert max(abs(v) for p in points for v in p['velocities']) <= .2+1e-9
    assert max(abs(a) for p in points for a in p['accelerations']) <= .2+1e-9
    assert points[0]['velocities'] == points[-1]['velocities'] == [0.]*7
    for forward, back in zip(points, reversed(backward)):
        assert forward['positions'] == back['positions']
        assert forward['velocities'] == [-v for v in back['velocities']]
        assert forward['accelerations'] == back['accelerations']


@pytest.mark.parametrize('bad', ['time', 'gap', 'nan', 'jump', 'names', 'reference', 'velocity'])
def test_invalid_recordings_rejected(bad):
    r = recording()
    if bad == 'time': r['points'][0]['t'] = .1
    if bad == 'gap': r['points'][1]['t'] = 1.
    if bad == 'nan': r['points'][1]['positions'][0] = math.nan
    if bad == 'jump': r['points'][1]['positions'][0] = .5
    if bad == 'names': r['joint_names'].reverse()
    if bad == 'reference': r['reference']['A2_J1'] = .1
    if bad == 'velocity': r['points'][1]['velocities'] = [math.nan]*7
    with pytest.raises(ValueError): validate_record(r)


def test_atomic_file_and_rejected_save_preserves_previous(tmp_path):
    path = tmp_path/'motion.json'
    good = recording(); save_record(path, good)
    assert load_record(path) == good
    original = path.read_bytes()
    bad = copy.deepcopy(good); bad['points'][0]['positions'][0] = 99
    with pytest.raises(ValueError): save_record(path, bad)
    assert path.read_bytes() == original
    assert path.stat().st_mode & 0o777 == 0o600


@pytest.mark.parametrize('speed', [0., -.1, math.nan, 1.])
def test_speed_scaling_never_defaults_to_full_speed(speed):
    with pytest.raises(ValueError): retime(recording()['points'], speed=speed)


def test_all_recording_sources_reject_oversized_sampling_gaps():
    r = recording()
    r['source'] = 'servo_command'
    r['points'][1]['t'] = 1.0
    r['points'][2]['t'] = 2.0
    with pytest.raises(ValueError, match='250 ms'):
        validate_record(r)



@pytest.mark.parametrize('source', ['feedback', 'servo_command'])
def test_source_metadata_roundtrips_and_old_records_still_load(tmp_path, source):
    r = recording(); path = tmp_path/'record.json'
    save_record(path, r)
    assert 'source' not in load_record(path)
    r['source'] = source
    save_record(path, r)
    assert load_record(path)['source'] == source
    r['source'] = 'raw_keyboard_target'
    with pytest.raises(ValueError, match='source'):
        validate_record(r)


def test_retime_is_continuous_and_does_not_stop_at_each_sample():
    raw = [dict(t=i * .05, positions=[.005 * i] * 7) for i in range(21)]
    out = retime(raw, .2, .2)
    assert out[0]['positions'] == raw[0]['positions']
    assert out[-1]['positions'] == raw[-1]['positions']
    assert out[0]['velocities'] == out[-1]['velocities'] == [0.] * 7
    assert max(abs(v) for p in out for v in p['velocities']) <= .2 + 1e-9
    assert max(abs(a) for p in out for a in p['accelerations']) <= .2 + 1e-9
    interior = out[1:-1]
    moving = [p for p in interior if max(abs(v) for v in p['velocities']) > 0.02]
    assert len(moving) > len(interior) * .7  # no rest-to-rest stop every 50 ms
    # Motion is not stretched into the previous per-sample rest-to-rest crawl.
    assert out[-1]['t'] <= raw[-1]['t'] * 4


def test_retime_preserves_holds_and_never_speeds_up():
    raw = [dict(t=0., positions=[0.] * 7), dict(t=.5, positions=[0.] * 7),
           dict(t=.6, positions=[.01] * 7), dict(t=1.5, positions=[.01] * 7)]
    out = retime(raw, .2, .2)
    assert out[-1]['t'] >= raw[-1]['t']
    # The middle and final holds remain stationary.
    assert any(abs(p['t'] - .5) < 1e-9 and p['positions'] == [0.] * 7 for p in out)
    assert out[-1]['positions'] == [.01] * 7
    assert all(p['velocities'] == [0.] * 7 for p in out[-2:])
