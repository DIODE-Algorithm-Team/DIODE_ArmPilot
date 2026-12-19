"""Exercise the phone calibration HTTP flow against the domain-49 mock only."""
import json
import math
import os
import pty
import select
import ssl
import time
import tempfile
import urllib.request

import rclpy
import tf2_ros
from geometry_msgs.msg import Pose
from moveit_msgs.msg import ServoStatus
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory
from visualization_msgs.srv import GetInteractiveMarkers

from check_servo_teleop import prepare_mock_arm
from diode_arm_teleop_app.imu_calibration import inverse, multiply, quaternion, angle

SESSION = 'imu-integration-phone-session'
BASE = 'https://127.0.0.1:18443'
SSL = ssl._create_unverified_context()


def axis_q(axis, degrees):
    half = math.radians(degrees) / 2
    norm = math.hypot(*axis)
    return [v / norm * math.sin(half) for v in axis] + [math.cos(half)]


def qdict(q):
    return dict(x=q[0], y=q[1], z=q[2], w=q[3])


def request(path, payload=None):
    data = None if payload is None else json.dumps(payload).encode()
    req = urllib.request.Request(BASE + path, data=data,
        headers={} if data is None else {'Content-Type': 'application/json'})
    try:
        with urllib.request.urlopen(req, context=SSL, timeout=3) as response:
            body = response.read()
            return response.status, json.loads(body) if body else None
    except urllib.error.HTTPError as exc:
        body = exc.read()
        return exc.code, json.loads(body) if body else None


def main():
    if os.environ.get('ROS_DOMAIN_ID') != '49':
        raise RuntimeError('Requires the isolated mock ROS_DOMAIN_ID=49')
    profile_dir = tempfile.TemporaryDirectory(prefix='imu-teleop-check-')
    rclpy.init()
    node = Node('imu_calibration_integration')
    joints, targets, paths = {}, [], []
    node.create_subscription(JointState, '/joint_states',
                             lambda msg: joints.update(zip(msg.name, msg.position)), 30)
    node.create_subscription(Pose, '/arm1/targetpose', targets.append, 30)
    node.create_subscription(JointTrajectory, '/arm1_controller/joint_trajectory',
                             paths.append, 100)
    node.create_subscription(ServoStatus, '/servo_arm1/status', lambda _: None, 20)
    buffer = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(buffer, node)
    params = node.create_client(GetParameters, '/robot_state_publisher/get_parameters')
    markers = node.create_client(GetInteractiveMarkers,
        '/rviz_moveit_motion_planning_display/robot_interaction_interactive_marker_topic/get_interactive_markers')
    pid = fd = None
    output = bytearray()

    def pump(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.01)
            if fd is not None and select.select([fd], [], [], 0)[0]:
                try:
                    output.extend(os.read(fd, 65536))
                except OSError:
                    pass

    def wait(predicate, seconds=15):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            pump(.03)
            if predicate():
                return
        raise AssertionError('Timed out waiting for mock; bridge output: ' +
                             output.decode('utf8', 'replace')[-2000:])

    def call(client, req):
        assert client.wait_for_service(timeout_sec=5)
        future = client.call_async(req)
        wait(future.done)
        return future.result()

    def capture(phase, q):
        samples = [q, [-v for v in q]] * 10
        status, body = request('/imu_calibration', dict(action='capture', session=SESSION,
            phase=phase, samples=[qdict(s) for s in samples], sample_age_ms=5))
        assert status == 200, body
        return body

    def current():
        t = buffer.lookup_transform('base_link', 'A2_J7', rclpy.time.Time()).transform
        p = Pose()
        p.position.x, p.position.y, p.position.z = t.translation.x, t.translation.y, t.translation.z
        p.orientation = t.rotation
        return p

    def get_marker():
        return call(markers, GetInteractiveMarkers.Request())

    try:
        wait(lambda: params.service_is_ready() and 'J0' in joints, 180)
        description = call(params, GetParameters.Request(names=['robot_description'])).values[0].string_value
        if 'mock_components/GenericSystem' not in description:
            raise RuntimeError('Not mock hardware')
        wait(lambda: len(joints) >= 17 and markers.service_is_ready(), 60)
        prepare_mock_arm(node, joints, wait, call, pump, 'arm1')
        left_before = {k: v for k, v in joints.items() if k.startswith('A1_J')}
        pid, fd = pty.fork()
        if pid == 0:
            os.execl('/bin/bash', 'bash', '-lc',
                'source /home/hgj/DIODE_ArmPilot/install/setup.bash && '
                'exec ros2 run diode_arm_teleop_app ar_teleop_node --ros-args '
                '-p teleop_mode:=keyboard -p port:=18765 -p web_port:=18443 -p arm:=arm1 '
                f'-p imu_calibration_file:={profile_dir.name}/profiles.json')
        wait(lambda: b'Web IMU page:' in output, 20)
        wait(lambda: node.count_publishers('/arm1/targetpose') >= 1)
        time.sleep(.1)
        pump(.3)
        assert not targets, 'Bridge emitted an unsolicited startup target'
        page_req = urllib.request.Request(BASE + '/', method='GET')
        with urllib.request.urlopen(page_req, context=SSL, timeout=3) as page_response:
            page = page_response.read().decode('utf8')
            assert page_response.status == 200 and '手机方向设置' in page
            assert '移到身体正前方' in page and '直接放到竖直向下' in page and '保存并使用' in page and '仅本次使用' in page
        status, initial = request('/imu_calibration')
        assert status == 200 and initial['arm'] == 'arm1' and initial['robot_state_link'] == 'A2_J7', initial
        assert initial['phase'] == 'idle' and not initial['paused']
        # An arbitrary sensor orientation, so this checks the inferred frame map too.
        mapping = quaternion([.31, -.47, .22, .79])
        origin = quaternion([-.2, .3, .4, .8])
        assert request('/imu_calibration', dict(action='start', session=SESSION, hand='right'))[1]['paused']
        origin_state = capture('origin', origin)
        assert origin_state['phase'] == 'front'
        inward_sensor = multiply(multiply(inverse(mapping), axis_q([0, 0, 1], 90)), mapping)
        front = multiply(inward_sensor, origin)
        assert capture('front', front)['phase'] == 'down'
        lower_sensor = multiply(multiply(inverse(mapping), axis_q([-1, 0, 0], 90)), mapping)
        # Consecutive rotations: no extra return-to-origin sample.
        assert capture('down', multiply(lower_sensor, front))['phase'] == 'review'
        assert not targets and not paths, 'Calibration capture emitted robot targets or trajectories'
        # Even direct keyboard/browser targets remain behind the pause.
        code, _ = request('/pose', dict(session=SESSION, qabs=qdict(origin), qrel=qdict([0, 0, 0, 1])))
        assert code == 204
        os.write(fd, b'\x1b[C')
        pump(.5)
        assert not targets and not paths, 'An input escaped the calibration pause'
        status, review = request('/imu_calibration', dict(action='apply', session=SESSION))
        assert status == 200 and review['calibrated'] and review['paused']
        status, _ = request('/imu_calibration', dict(action='resume', session='another-phone',
            qabs=qdict(origin), sample_age_ms=5))
        assert status == 400, 'Another phone took over an applied calibration'
        status, resumed = request('/imu_calibration', dict(action='resume', session=SESSION,
            qabs=qdict(origin), sample_age_ms=5))
        assert status == 200 and not resumed['paused']
        assert not targets and not paths, 'Realignment itself generated motion'
        # A small calibrated base +Z command must reach the actual right-arm goal.
        target_q = multiply(axis_q([0, 0, 1], 2), quaternion([0, 0, 0, 1]))
        qabs = multiply(multiply(multiply(inverse(mapping), target_q), mapping), origin)
        status, _ = request('/pose', dict(session=SESSION, qabs=qdict(qabs),
            qrel=qdict(multiply(inverse(origin), qabs))))
        assert status == 204
        wait(lambda: bool(targets) and bool(paths), 10)
        expected = targets[-1]
        response = get_marker()
        marker = next(m for m in response.markers if m.name == 'EE:goal_A2_J7')
        assert angle([marker.pose.orientation.x, marker.pose.orientation.y,
                      marker.pose.orientation.z, marker.pose.orientation.w],
                     [expected.orientation.x, expected.orientation.y,
                      expected.orientation.z, expected.orientation.w]) < .01
        wait(lambda: len(paths) > 15)
        assert max(abs(joints[k] - v) for k, v in left_before.items()) < 1e-5
        print('PASS guided HTTP calibration: side -> front -> down without return, apply, session guard, no-motion resume')
        print('PASS calibrated phone yaw updates actual RViz EE:goal_A2_J7; left arm unchanged')
    finally:
        if pid is not None and pid > 0:
            os.write(fd, b'\x03')
            pump(1.5)
            os.waitpid(pid, 0)
        node.destroy_node()
        rclpy.shutdown()
        profile_dir.cleanup()


if __name__ == '__main__':
    main()
