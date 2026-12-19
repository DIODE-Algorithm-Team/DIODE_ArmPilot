"""Validated joint-space recordings and rest-to-rest playback; no ROS or hardware."""
import json
import math
import os
from pathlib import Path
import tempfile

from .serial_protocol import JOINT_NAMES


def arm_names(arm):
    if arm not in ('arm0', 'arm1'):
        raise ValueError('arm must be arm0 or arm1')
    prefix = 'A1' if arm == 'arm0' else 'A2'
    return tuple(f'{prefix}_J{i}' for i in range(1, 8))


def positions(values, names=JOINT_NAMES):
    if not isinstance(values, dict) or set(values) != set(names):
        raise ValueError('missing or unexpected joints')
    out = {}
    for name in names:
        value = values[name]
        if isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value):
            raise ValueError('invalid joint position')
        lo, hi = (0., .02) if 'gripper' in name else (-math.pi, math.pi)
        if not lo <= value <= hi:
            raise ValueError(f'{name} outside position limits')
        out[name] = float(value)
    return out


def validate_record(record):
    if not isinstance(record, dict) or record.get('version') != 1:
        raise ValueError('unsupported recording format')
    names = arm_names(record.get('arm'))
    if record.get('joint_names') != list(names):
        raise ValueError('recording joint order mismatch')
    source = record.get('source', 'feedback')
    if source not in ('feedback', 'servo_command'):
        raise ValueError('unsupported recording source')
    reference = positions(record.get('reference'))
    points = record.get('points')
    if not isinstance(points, list) or not 2 <= len(points) <= 12000:
        raise ValueError('record 2..12000 frames')
    previous = -1.
    old = None
    for index, point in enumerate(points):
        if not isinstance(point, dict):
            raise ValueError('invalid point')
        t = point.get('t')
        if isinstance(t, bool) or not isinstance(t, (int, float)) or not math.isfinite(t):
            raise ValueError('invalid sample time')
        if t < 0 or t <= previous or (index == 0 and t != 0) or t > 600:
            raise ValueError('non-increasing/invalid recording times')
        if index and t - previous > .25:
            raise ValueError('recording sample gap exceeds 250 ms')
        q = positions(dict(zip(names, point.get('positions', []))), names)
        if len(point.get('positions', [])) != len(names):
            raise ValueError('invalid point positions')
        if old and max(abs(q[n]-old[n]) for n in names) > .2:
            raise ValueError('recording contains joint jump')
        if index == 0 and max(abs(q[n]-reference[n]) for n in names) > 1e-6:
            raise ValueError('reference does not match first recorded pose')
        velocity = point.get('velocities')
        if velocity is not None and (not isinstance(velocity, list) or len(velocity) != 7 or
            any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or abs(v) > 1 for v in velocity)):
            raise ValueError('invalid recorded velocities')
        old, previous = q, t
    return record


def save_record(path, record):
    validate_record(record)
    path = Path(path).expanduser()
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(prefix='.motion-', dir=path.parent)
    try:
        with os.fdopen(fd, 'w') as f:
            json.dump(record, f, allow_nan=False, ensure_ascii=False)
            f.write('\n'); f.flush(); os.fsync(f.fileno())
        os.replace(tmp, path)
    finally:
        if os.path.exists(tmp):
            os.unlink(tmp)


def load_record(path):
    with Path(path).expanduser().open('rb') as f:
        data = f.read(4_000_001)
    if len(data) > 4_000_000:
        raise ValueError('recording too large')
    return validate_record(json.loads(data))


def retime(points, speed=.2, acceleration=.2):
    """Smooth, continuous, speed/acceleration-limited rest-to-rest playback.

    Recorded samples stay as waypoints instead of becoming independent
    rest-to-rest segments. Each contiguous motion block is lightly smoothed,
    then time-scaled just enough to respect joint speed and acceleration
    limits; holds keep their original length and capture is never sped up.
    """
    if not (0 < speed <= .5 and 0 < acceleration <= .5):
        raise ValueError('speed/acceleration must be in (0, 0.5]')
    if len(points) < 2:
        raise ValueError('trajectory needs at least two points')
    times, poses = [], []
    for point in points:
        values = point.get('positions')
        if not isinstance(values, list) or len(values) != 7 or not all(
                not isinstance(v, bool) and isinstance(v, (int, float)) and math.isfinite(v)
                for v in values):
            raise ValueError('invalid trajectory dimensions')
        times.append(float(point['t']))
        poses.append([float(v) for v in values])
    if any(b <= a for a, b in zip(times, times[1:])):
        raise ValueError('trajectory times must increase')
    base = times[0]
    times = [t - base for t in times]

    def max_delta(a, b):
        return max(abs(y - x) for x, y in zip(a, b))

    # Split into stationary holds and contiguous moving blocks. Split a
    # moving block at a direction reversal so playback does not reverse
    # velocity at speed.
    tokens = []
    block = None
    prev_delta = None
    for i in range(len(poses) - 1):
        delta = [b - a for a, b in zip(poses[i], poses[i + 1])]
        if max_delta(poses[i], poses[i + 1]) <= 1e-12:
            if block is not None:
                tokens.append(block)
                block = None
            tokens.append(('hold', poses[i], times[i + 1] - times[i]))
            prev_delta = None
            continue
        if block is not None and prev_delta is not None and sum(
                a * b for a, b in zip(prev_delta, delta)) < 0:
            tokens.append(block)
            block = None
        if block is None:
            block = dict(ts=[times[i]], ways=[poses[i]])
        block['ts'].append(times[i + 1])
        block['ways'].append(poses[i + 1])
        prev_delta = delta
    if block is not None:
        tokens.append(block)

    sigma = .1  # seconds; removes sampling jitter without distorting the motion

    def smooth(ts, qs):
        n = len(ts)
        out = [list(qs[0])]
        for i in range(1, n - 1):
            indices = [j for j in range(n) if abs(ts[j] - ts[i]) <= 3.5 * sigma]
            weights = [math.exp(-.5 * ((ts[j] - ts[i]) / sigma) ** 2) for j in indices]
            total = sum(weights)
            out.append([sum(w * qs[j][k] for j, w in zip(indices, weights)) / total
                        for k in range(7)])
        out.append(list(qs[-1]))
        return out

    output = [dict(t=0., positions=list(poses[0]), velocities=[0.]*7, accelerations=[0.]*7)]
    clock = 0.
    for token in tokens:
        if isinstance(token, tuple) and token[0] == 'hold':
            clock += token[2]
            if len(output) + 1 > 100000:
                raise ValueError('retimed trajectory too large')
            output.append(dict(t=clock, positions=list(token[1]),
                               velocities=[0.]*7, accelerations=[0.]*7))
            continue
        ts, qs = token['ts'], token['ways']
        duration = ts[-1] - ts[0]
        if duration <= 0:
            continue
        smoothed = smooth(ts, qs)
        n = len(ts)
        velocities = [[0.]*7 for _ in range(n)]
        accelerations = [[0.]*7 for _ in range(n)]
        for i in range(1, n - 1):
            span = ts[i + 1] - ts[i - 1]
            velocities[i] = [(smoothed[i + 1][k] - smoothed[i - 1][k]) / span for k in range(7)]
        for i in range(1, n - 1):
            span = ts[i + 1] - ts[i - 1]
            accelerations[i] = [(velocities[i + 1][k] - velocities[i - 1][k]) / span
                                for k in range(7)]
        vmax = max(abs(v) for row in velocities for v in row)
        amax = max(abs(a) for row in accelerations for a in row)
        scale = max(1., vmax / speed,
                    math.sqrt(amax / acceleration) if amax > 0 else 1.)
        if len(output) + n - 1 > 100000:
            raise ValueError('retimed trajectory too large')
        for i in range(1, n):
            output.append(dict(t=clock + (ts[i] - ts[0]) * scale,
                               positions=smoothed[i],
                               velocities=[v / scale for v in velocities[i]],
                               accelerations=[a / (scale * scale) for a in accelerations[i]]))
        clock += duration * scale
    return output

def reverse(points):
    end = points[-1]['t']
    return [dict(t=end-p['t'], positions=list(p['positions']),
        velocities=[-v for v in p.get('velocities', [0.]*7)],
        accelerations=list(p.get('accelerations', [0.]*7))) for p in reversed(points)]
