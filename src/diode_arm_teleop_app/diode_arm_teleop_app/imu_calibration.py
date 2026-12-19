"""Two measured rotations align IMU world axes with robot base axes.

This module never commands motion. The shoulder gestures are consecutive: arm out to the side, then in front,
then down. The second delta starts at the recorded front pose, not the origin.
Robot body directions at base zero: right +X, front +Y, up +Z. Inward sweep
is +Z for the right hand and -Z for the left; lowering from front is -X.
A saved profile also keeps the side-pose phone-local map. After reload, one
known side pose rebinds the sensor heading; an old world-frame map alone is
never used to drive a new browser session.
"""
import math


def quaternion(value):
    """Validate and normalize xyzw, accepting the web JSON representation."""
    try:
        q = [float(value[k]) for k in ('x', 'y', 'z', 'w')] if isinstance(value, dict) else [float(v) for v in value]
    except (KeyError, TypeError, ValueError, OverflowError) as exc:
        raise ValueError('没有读懂手机发来的方向。请保持本页打开，检查运动传感器权限后重试。') from exc
    if len(q) != 4 or not all(math.isfinite(v) for v in q):
        raise ValueError('手机发来的方向数据不完整或异常，请检查传感器权限后重试。')
    n = math.hypot(*q)
    if not math.isfinite(n) or n < 1e-9:
        raise ValueError('手机发来的方向数据异常，请稍等片刻后重新记录。')
    return [v/n for v in q]


def multiply(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return [aw*bx+ax*bw+ay*bz-az*by, aw*by-ax*bz+ay*bw+az*bx,
            aw*bz+ax*by-ay*bx+az*bw, aw*bw-ax*bx-ay*by-az*bz]


def inverse(q):
    return [-q[0], -q[1], -q[2], q[3]]


def rotate(q, v):
    return multiply(multiply(q, list(v)+[0.]), inverse(q))[:3]


def angle(a, b):
    return math.degrees(2*math.acos(min(1., abs(sum(x*y for x, y in zip(a, b))))))


def _unit(v):
    n = math.hypot(*v)
    if n < 1e-8:
        raise ValueError('两个动作的方向没有区分开，这一步没有记上。请只动肩膀，不要额外弯肘或转手腕。')
    return [x/n for x in v]


def _cross(a, b):
    return [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]


def _matrix_quaternion(r):
    # Choose the largest component, including near-180-degree maps.
    candidates = [1+r[0][0]-r[1][1]-r[2][2], 1-r[0][0]+r[1][1]-r[2][2],
                  1-r[0][0]-r[1][1]+r[2][2], 1+r[0][0]+r[1][1]+r[2][2]]
    i = max(range(4), key=candidates.__getitem__)
    t = math.sqrt(max(0., candidates[i]))*2
    if i == 3:
        q = [(r[2][1]-r[1][2])/t, (r[0][2]-r[2][0])/t, (r[1][0]-r[0][1])/t, t/4]
    else:
        j, k = (i+1) % 3, (i+2) % 3
        q = [0., 0., 0., 0.]
        q[i], q[j], q[k], q[3] = t/4, (r[i][j]+r[j][i])/t, (r[i][k]+r[k][i])/t, (r[k][j]-r[j][k])/t
    return quaternion(q)


def stable_pose(samples):
    if not isinstance(samples, list) or not 10 <= len(samples) <= 80:
        raise ValueError('收到的手机数据数量不合要求，这一步没有记上。请保持本页打开、拿稳手机，再点一次记录。')
    qs = [quaternion(q) for q in samples]
    anchor = qs[0]
    signed = [q if sum(a*b for a, b in zip(anchor, q)) >= 0 else [-v for v in q] for q in qs]
    mean = quaternion([sum(q[i] for q in signed) for i in range(4)])
    if max(angle(mean, q) for q in qs) > 3.:
        raise ValueError('刚才记录时手机还在动，这一步没有记上。先摆好姿势，再点一次按钮；倒数时保持不动。')
    return mean


def measured_axis(start, end):
    # Spatial delta, in the sensor/world frame, not the starting phone frame.
    dq = quaternion(multiply(end, inverse(start)))
    if dq[3] < 0:
        dq = [-v for v in dq]
    degrees = math.degrees(2*math.acos(min(1., dq[3])))
    if not 70. <= degrees <= 110.:
        raise ValueError(f'这次测到转了 {degrees:.1f}°，需要转大约四分之一圈（90°），这一步没有记上。')
    return _unit(dq[:3]), degrees


def solve_map(first_axis, second_axis, hand):
    dot = sum(a*b for a, b in zip(first_axis, second_axis))
    if abs(dot) > math.sin(math.radians(15)):
        raise ValueError('两个动作的方向不符合要求，这一步没有记上。请只动肩膀，不要额外弯肘或转手腕。')
    def basis(first, second):
        # Symmetric orthogonalization gives equal weight to both gestures.
        a = _unit([x+y for x, y in zip(first, second)])
        b = _unit([x-y for x, y in zip(first, second)])
        return a, b, _cross(a, b)
    source = basis(first_axis, second_axis)
    # Side -> front changes yaw sign with the actual hand holding the phone.
    # Front -> down has the same spatial rotation for both hands.
    dest = basis([0., 0., 1. if hand == 'right' else -1.], [-1., 0., 0.])
    matrix = [[sum(dest[k][i]*source[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
    return _matrix_quaternion(matrix), math.degrees(math.acos(max(-1., min(1., dot))))


class ImuCalibration:
    """Three recorded poses -> review -> apply; no return-to-origin step."""
    def __init__(self):
        self.phase = 'idle'
        self.session = None
        self.active_session = None
        self.mapping = None
        self.reference_map = None
        self.profile_id = self.profile_name = None
        self.needs_reference = False
        self._previous_state = None
        self.candidate = None
        self.hand = 'right'
        self.metrics = {}
        self.origin = self.front = self.first_axis = None

    @property
    def collecting(self):
        return self.phase in ('origin', 'front', 'down', 'review')

    def start(self, session, hand='right'):
        if not isinstance(session, str) or not 8 <= len(session) <= 128:
            raise ValueError('没有认出当前手机页面，请刷新页面后重新设置。')
        if hand not in ('right', 'left'):
            raise ValueError('请选择你实际拿手机的那只手：右手或左手。')
        if self.collecting and self.session != session:
            raise ValueError('另一个手机页面正在设置方向，请先在那个页面点“退出设置，手机保持暂停”。')
        if not self.collecting:
            self._previous_state = (self.hand, dict(self.metrics)) if self.mapping else None
        self.session, self.hand = session, hand
        self.phase, self.candidate, self.metrics = 'origin', None, {}
        self.origin = self.front = self.first_axis = None

    def check_session(self, session):
        if session != self.session:
            raise ValueError('请回到开始设置的那个手机页面操作；当前页面不能接着记录。')

    def capture(self, session, samples, age_ms):
        self.check_session(session)
        if self.phase not in ('origin', 'front', 'down'):
            raise ValueError('现在不能记录姿势，请按页面提示完成当前这一步。')
        if not isinstance(age_ms, (int, float)) or not math.isfinite(age_ms) or not 0 <= age_ms <= 250:
            raise ValueError('手机方向数据中断了，这一步没有记上。请保持本页打开，允许运动传感器权限后再试。')
        q = stable_pose(samples)
        if self.phase == 'origin':
            self.origin, self.phase = q, 'front'
        elif self.phase == 'front':
            try:
                axis, degrees = measured_axis(self.origin, q)
            except ValueError as exc:
                raise ValueError(f'{exc} 请把手臂重新抬到身体侧面，再只动肩膀移到正前方，停住后记录。') from exc
            self.first_axis, self.front = axis, q
            self.metrics['front_degrees'], self.phase = degrees, 'down'
        else:
            try:
                second, degrees = measured_axis(self.front, q)
                candidate, separation = solve_map(self.first_axis, second, self.hand)
            except ValueError as exc:
                raise ValueError(f'{exc} 请先把手臂抬回身体正前方，再直接放到竖直向下；不用回到身体侧面。') from exc
            self.candidate = candidate
            self.metrics.update(down_degrees=degrees, axis_separation_degrees=separation)
            self.phase = 'review'

    def candidate_profile(self, session):
        self.check_session(session)
        if self.phase != 'review' or self.candidate is None or self.origin is None:
            raise ValueError('还没有记录完两个动作，请先按提示做完前面几步。')
        return dict(hand=self.hand, mapping=list(self.candidate),
                    reference_map=quaternion(multiply(self.candidate, self.origin)),
                    metrics=dict(self.metrics))

    def apply(self, session):
        candidate = self.candidate_profile(session)
        self.mapping, self.active_session = candidate['mapping'], session
        self.reference_map = candidate['reference_map']
        self.profile_id = self.profile_name = None
        self.needs_reference = False
        self._previous_state = None
        self.phase = 'ready'

    def load_profile(self, profile):
        self.mapping = quaternion(profile['mapping'])
        self.reference_map = quaternion(profile['reference_map'])
        self.hand, self.metrics = profile['hand'], dict(profile['metrics'])
        self.profile_id, self.profile_name = profile['id'], profile['name']
        self.phase, self.needs_reference = 'ready', True
        self.active_session = self.session = self.candidate = None
        self.origin = self.front = self.first_axis = self._previous_state = None

    def bind_reference(self, session, phone_side_pose):
        if not isinstance(session, str) or not 8 <= len(session) <= 128:
            raise ValueError('没有认出当前手机页面，请刷新后重试。')
        if self.profile_id is None or self.reference_map is None:
            raise ValueError('请先选择一套已保存的标定。')
        # C = old_world_map * old_side_pose is phone-local and survives a
        # sensor heading reset H. C * inv(H * side_pose) cancels that reset.
        self.mapping = quaternion(multiply(self.reference_map, inverse(quaternion(phone_side_pose))))
        self.active_session = self.session = session
        self.needs_reference = False

    def cancel(self, session):
        if self.collecting:
            self.check_session(session)
        if self._previous_state is not None:
            self.hand, self.metrics = self._previous_state
        elif self.mapping is None:
            self.metrics = {}
        self._previous_state = None
        self.phase, self.candidate = 'ready' if self.mapping else 'idle', None

    def status(self):
        return dict(phase=self.phase, calibrated=self.mapping is not None,
                    active_session=self.active_session, hand=self.hand,
                    profile_id=self.profile_id, profile_name=self.profile_name,
                    needs_reference=self.needs_reference,
                    metrics=dict(self.metrics), mapping=self.mapping)
