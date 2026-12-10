"""Drive the real keyboard CLI against an isolated mock demo (sends motion).

ROS_DOMAIN_ID=49 python3 src/robot_moveit_core/test/check_j0_teleop.py
Never use on real hardware. Checks mock plugin before sending motion.
"""
import json
import math
import os
import pty
import select
import ssl
import time
import urllib.request

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import Log
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from std_srvs.srv import SetBool
from geometry_msgs.msg import Pose
from moveit_msgs.msg import DisplayTrajectory
import tf2_ros


def main():
    if os.environ.get('ROS_DOMAIN_ID') != '49':
        raise RuntimeError('Requires dedicated ROS_DOMAIN_ID=49 mock demo')
    rclpy.init()
    node = Node('j0_keyboard_integration_check')
    joints, logs, arm_targets = {}, [], []
    subscriptions = [
        node.create_subscription(JointState, '/joint_states',
                                 lambda msg: joints.update(zip(msg.name, msg.position)), 30),
        node.create_subscription(Log, '/rosout', logs.append, 100),
        node.create_subscription(Pose, '/arm0/targetpose', arm_targets.append, 30),
    ]
    buffer = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(buffer, node)
    previews = []
    preview_sub = node.create_subscription(
        DisplayTrajectory, '/display_planned_path', previews.append, 10)
    mode = node.create_client(SetBool, '/teleop/j0_mode')
    params = node.create_client(GetParameters, '/robot_state_publisher/get_parameters')
    pub = node.create_publisher(Float64, '/j0/target_angle', 1)
    pid, fd = None, None
    output = bytearray()

    def pump(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=min(.02, max(0., end-time.monotonic())))
            if fd is not None and select.select([fd], [], [], 0)[0]:
                try:
                    output.extend(os.read(fd, 65536))
                except OSError:
                    pass

    def wait(check, seconds=10):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            pump(.05)
            if check():
                return
        raise AssertionError('Timeout: ' + output.decode('utf8', 'replace')[-3500:])

    def call(client, request):
        future = client.call_async(request)
        wait(future.done)
        return future.result()

    def key(data):
        os.write(fd, data)

    def log_key(data, marker):
        start = len(output)
        key(data)
        wait(lambda: marker.encode() in output[start:])

    def actual():
        return math.degrees(joints['J0'])

    def arrived(degrees):
        wait(lambda: abs(actual()-degrees) < .05)
        pump(.6)  # controller result + fresh TF after arrival
        assert max(abs(joints[k]-v) for k, v in arm_initial.items()) < 1e-5
        print('PASS actual J0', round(actual(), 3), 'deg; arm joints unchanged', flush=True)

    def phone(degrees):
        q = math.radians(degrees) / 2
        req = urllib.request.Request('https://127.0.0.1:18443/pose',
            data=json.dumps({'qrel': dict(x=0., y=0., z=math.sin(q), w=math.cos(q))}).encode(),
            headers={'Content-Type': 'application/json'})
        with urllib.request.urlopen(req, context=ssl._create_unverified_context(), timeout=2) as response:
            assert response.status == 204

    try:
        wait(lambda: mode.service_is_ready() and params.service_is_ready() and
             pub.get_subscription_count() > 0 and 'J0' in joints, 180)
        request = GetParameters.Request()
        request.names = ['robot_description']
        description = call(params, request).values[0].string_value
        assert 'mock_components/GenericSystem' in description, 'Not a mock robot!'
        arm_initial = {k: v for k, v in joints.items() if k.startswith(('A1_J', 'A2_J'))}
        assert len(arm_initial) == 14
        assert abs(actual()) < .05, 'Test expects initial J0=0'
        # Recover test mode only (after a previous failed check).
        request = SetBool.Request()
        request.data = False
        assert call(mode, request).success
        # Wrong mode must not execute even a valid J0 target.
        pub.publish(Float64(data=math.radians(1)))
        pump(.5)
        assert abs(actual()) < .05
        pid, fd = pty.fork()
        if pid == 0:
            os.execl('/bin/bash', 'bash', '-lc',
                'source /home/hgj/DIODE_ArmPilot/install/setup.bash && '
                'exec ros2 run diode_arm_teleop_app ar_teleop_node --ros-args '
                '-p teleop_mode:=keyboard -p port:=18765 -p web_port:=18443')
        wait(lambda: b'Web IMU page:' in output, 15)
        pump(2.)  # allow discovery of the new bridge joint-state subscription
        assert not arm_targets, 'Unsolicited startup arm target'
        log_key(b'4', '[J0] angle mode:')
        pump(.2)
        phone(0)
        phone(10)
        pump(.4)
        assert not arm_targets, 'Phone arm target escaped J0 pause'
        tf_before = buffer.lookup_transform('base_link', 'A1_J7', rclpy.time.Time())
        log_key(b'\x1b[C', 'requested angle +1.0')
        arrived(1)
        tf_after = buffer.lookup_transform('base_link', 'A1_J7', rclpy.time.Time())
        a, b = tf_before.transform.translation, tf_after.transform.translation
        assert math.dist([a.x,a.y,a.z], [b.x,b.y,b.z]) > .001, 'J0 did not move tool TF'
        log_key(b's', 'step -> 2 deg')
        log_key(b'\x1b[C', 'requested angle +3.0')
        arrived(3)
        log_key(b'\x1b[D', 'requested angle +1.0')
        arrived(1)
        log_key(b'0', 'requested angle +0.0')
        arrived(0)
        log_key(b'\x1b[D', 'requested angle -2.0')
        arrived(-2)
        log_key(b'0', 'requested angle +0.0')
        arrived(0)
        for value, marker in [(31., 'allowed range'), (11., 'more than 10 deg'),
                              (float('nan'), 'allowed range')]:
            first = len(logs)
            pub.publish(Float64(data=math.radians(value)))
            wait(lambda: any(msg.name == 'hello_moveit_j0' and marker in msg.msg
                             for msg in logs[first:]))
            assert abs(actual()) < .05
        print('PASS executor rejects range, jump and NaN targets without motion', flush=True)
        # A five-degree motion must deny mode changes until complete.
        log_key(b's', 'step -> 5 deg')
        log_key(b'\x1b[C', 'requested angle +5.0')
        wait(lambda: .15 < actual() < 4.8)
        request = SetBool.Request()
        request.data = False
        response = call(mode, request)
        assert not response.success and 'busy' in response.message, response
        print('PASS motion-busy mode interlock', flush=True)
        arrived(5)
        log_key(b'0', 'requested angle +0.0')
        arrived(0)
        # Queue an arm command while paused; the executor must discard it.
        arm_pub = node.create_publisher(Pose, '/arm0/targetpose', 1)
        pump(.3)
        first = len(logs)
        ignored = Pose()
        ignored.orientation.w = 1.
        arm_pub.publish(ignored)
        pump(.3)
        assert not any(msg.name == 'hello_moveit_arm0' and 'Target delta' in msg.msg
                       for msg in logs[first:])
        log_key(b'1', 'arm mode resumed from actual pose')
        pump(.4)
        count = len(arm_targets)
        phone(10)  # old nonzero relative phone pose must stay blocked
        pump(.4)
        assert len(arm_targets) == count, 'Stale phone reference resumed'
        req = urllib.request.Request('https://127.0.0.1:18443/pose',
            data=b'{"reset": true}', headers={'Content-Type': 'application/json'})
        with urllib.request.urlopen(req, context=ssl._create_unverified_context(), timeout=2) as res:
            assert res.status == 204
        phone(0)
        pump(.3)
        assert len(arm_targets) == count
        first = len(logs)
        preview_count = len(previews)
        phone(2)
        wait(lambda: len(arm_targets) > count)
        wait(lambda: any(msg.name == 'hello_moveit_arm0' and msg.msg == 'Execution succeeded.'
                         for msg in logs[first:]))
        wait(lambda: len(previews) > preview_count)
        preview = previews[-1]
        assert preview.trajectory, 'Arm preview has no trajectory'
        assert 'A1_J1' in preview.trajectory[0].joint_trajectory.joint_names
        print('PASS phone arm goal published trajectory to RViz display_planned_path', flush=True)
        first = len(logs)
        phone(0)
        wait(lambda: any(msg.name == 'hello_moveit_arm0' and msg.msg == 'Execution succeeded.'
                         for msg in logs[first:]))
        # Valid target ignored again after leaving J0 mode.
        pub.publish(Float64(data=math.radians(1)))
        pump(.4)
        assert abs(actual()) < .05
        print('PASS arm resume re-sync and inactive-mode J0 rejection', flush=True)
        print('PASS real keyboard: J0 +1/+3/+1/0/-2/0/+5/0 deg', flush=True)
    finally:
        if pid is not None and pid > 0:
            os.write(fd, b'\x03')
            pump(1.5)
            os.waitpid(pid, 0)
        path = '/tmp/j0_keyboard_check.log'
        with open(path, 'wb') as f:
            f.write(output)
        print('Keyboard output:', path, flush=True)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
