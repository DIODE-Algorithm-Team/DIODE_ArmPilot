"""Drive the real keyboard CLI against an isolated mock demo (sends motion).

ROS_DOMAIN_ID=49 python3 src/robot_moveit_core/test/check_j0_teleop.py
Never use on real hardware. Checks mock plugin before sending motion.
"""
import argparse
import asyncio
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
from rclpy.node import Node
from rcl_interfaces.msg import Log
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from std_srvs.srv import SetBool
from geometry_msgs.msg import Pose
import tf2_ros
import websockets
from trajectory_msgs.msg import JointTrajectory
from visualization_msgs.srv import GetInteractiveMarkers

from check_servo_teleop import prepare_mock_arm


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--with-servo', action='store_true',
                        help='Prepare a bent mock posture and check actual arm following')
    parser.add_argument('--arm', choices=['arm0', 'arm1'], default='arm1')
    parser.add_argument('--require-rviz', action='store_true',
                        help='Also check the real RViz goal; implies --with-servo')
    options = parser.parse_args()
    arm = options.arm
    prefix = 'A2_J' if arm == 'arm1' else 'A1_J'
    link = prefix+'7'
    options.with_servo = options.with_servo or options.require_rviz
    if os.environ.get('ROS_DOMAIN_ID') != '49':
        raise RuntimeError('Requires dedicated ROS_DOMAIN_ID=49 mock demo')
    profile_dir = tempfile.TemporaryDirectory(prefix='imu-teleop-check-')
    rclpy.init()
    node = Node('j0_keyboard_integration_check')
    joints, logs, arm_targets = {}, [], []
    subscriptions = [
        node.create_subscription(JointState, '/joint_states',
                                 lambda msg: joints.update(zip(msg.name, msg.position)), 30),
        node.create_subscription(Log, '/rosout', logs.append, 100),
        node.create_subscription(Pose, f'/{arm}/targetpose', arm_targets.append, 30),
    ]
    buffer = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(buffer, node)
    paths = []
    subscriptions.append(node.create_subscription(
        JointTrajectory, f'/{arm}_controller/joint_trajectory',
        lambda msg: paths.append((time.monotonic(), msg)), 100))
    markers = node.create_client(GetInteractiveMarkers,
        '/rviz_moveit_motion_planning_display/robot_interaction_interactive_marker_topic/get_interactive_markers')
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
        assert client.wait_for_service(timeout_sec=5)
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

    def phone_action(action):
        payload = dict(action=action, session='keyboard-phone-independence')
        if action == 'resume':
            payload.update(qabs=dict(x=0., y=0., z=0., w=1.), sample_age_ms=0)
        req = urllib.request.Request('https://127.0.0.1:18443/imu_calibration',
            data=json.dumps(payload).encode(), headers={'Content-Type': 'application/json'})
        with urllib.request.urlopen(req, context=ssl._create_unverified_context(), timeout=2) as response:
            assert response.status == 200
            return json.load(response)

    try:
        wait(lambda: mode.service_is_ready() and params.service_is_ready() and
             pub.get_subscription_count() > 0 and 'J0' in joints, 180)
        request = GetParameters.Request()
        request.names = ['robot_description']
        description = call(params, request).values[0].string_value
        if 'mock_components/GenericSystem' not in description:
            raise RuntimeError('Not a mock robot!')
        assert abs(actual()) < .05, 'Test expects initial J0=0'
        assert call(mode, SetBool.Request(data=False)).success
        if options.with_servo:
            prepare_mock_arm(node, joints, wait, call, pump, arm)
        arm_initial = {k: v for k, v in joints.items() if k.startswith(('A1_J', 'A2_J'))}
        assert len(arm_initial) == 14
        # Wrong mode must not execute even a valid J0 target.
        pub.publish(Float64(data=math.radians(1)))
        pump(.5)
        assert abs(actual()) < .05
        pid, fd = pty.fork()
        if pid == 0:
            os.execl('/bin/bash', 'bash', '-lc',
                'source /home/hgj/DIODE_ArmPilot/install/setup.bash && '
                'exec ros2 run diode_arm_teleop_app ar_teleop_node --ros-args '
                f'-p teleop_mode:=keyboard -p port:=18765 -p web_port:=18443 -p arm:={arm} '
                f'-p imu_calibration_file:={profile_dir.name}/profiles.json')
        wait(lambda: b'Web IMU page:' in output, 15)
        pump(2.)  # allow discovery of the new bridge joint-state subscription
        assert not arm_targets, 'Unsolicited startup arm target'
        log_key(b'4', '[J0] angle mode:')
        pump(.2)
        phone(0)
        phone(10)
        pump(.4)
        assert not arm_targets, 'Phone arm target escaped J0 pause'
        tf_before = buffer.lookup_transform('base_link', link, rclpy.time.Time())
        log_key(b'\x1b[C', 'requested angle +1.0')
        arrived(1)
        tf_after = buffer.lookup_transform('base_link', link, rclpy.time.Time())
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
        arm_pub = node.create_publisher(Pose, f'/{arm}/targetpose', 1)
        pump(.3)
        path_count = len(paths)
        ignored = Pose()
        ignored.orientation.w = 1.
        arm_pub.publish(ignored)
        pump(.3)
        assert len(paths) == path_count, 'Arm output escaped J0 mode'
        assert max(abs(joints[k]-v) for k, v in arm_initial.items()) < 1e-5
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
        path_count = len(paths)
        phone(2)
        wait(lambda: len(arm_targets) > count)
        print('PASS phone input reaches arm target after re-sync', flush=True)
        if options.with_servo:
            def current_pose():
                t = buffer.lookup_transform('base_link', link, rclpy.time.Time()).transform
                pose = Pose()
                pose.position.x, pose.position.y, pose.position.z = t.translation.x, t.translation.y, t.translation.z
                pose.orientation = t.rotation
                return pose

            def error(a, b):
                qa, qb = a.orientation, b.orientation
                dot = abs(qa.x*qb.x+qa.y*qb.y+qa.z*qb.z+qa.w*qb.w)
                return (math.dist([a.position.x, a.position.y, a.position.z],
                                  [b.position.x, b.position.y, b.position.z]),
                        2*math.acos(min(1., dot)))

            def check_goal(goal):
                pe, ae = error(current_pose(), goal)
                assert pe < .0015 and ae < .015, (pe, ae)
                if options.require_rviz:
                    result = call(markers, GetInteractiveMarkers.Request())
                    marker = next(m for m in result.markers if m.name == 'EE:goal_'+link)
                    pe, ae = error(marker.pose, goal)
                    assert pe < .0015 and ae < .015, ('RViz goal', pe, ae)

            # Held phone data must refresh an unchanged Servo target.
            held_start = time.monotonic()
            while time.monotonic() - held_start < 2.:
                phone(2)
                pump(.05)
            assert len(paths) > path_count+80, len(paths)-path_count
            assert paths[-1][0] > time.monotonic()-.15, 'Held live pose expired'
            check_goal(arm_targets[-1])
            print('PASS HTTPS held-pose heartbeat: actual tool and goal', flush=True)
            pump(1.2)
            count, path_count = len(arm_targets), len(paths)
            stopped = dict(joints)
            pump(.5)
            assert len(arm_targets) == count and len(paths) == path_count
            assert max(abs(joints[k]-v) for k, v in stopped.items()) < 1e-4
            print('PASS phone silence: target and controller streams stopped', flush=True)
            paused = phone_action('pause')
            assert paused['paused'] and not paused['keyboard_blocked']
            for axis in b'123':
                log_key(b'r', 'synced to actual EE pose')
                pump(.2)
                key(bytes([axis]))
                pump(.1)
                count, path_count = len(arm_targets), len(paths)
                before = current_pose()
                phone(10)  # Late phone data must remain blocked, but keys must work.
                pump(.15)
                assert len(arm_targets) == count
                log_key(bytes([27])+b'[C', '[keyboard] '+ 'XYZ'[axis-ord('1')])
                wait(lambda: len(arm_targets) > count and len(paths) > path_count+20)
                pump(1.1)
                goal = arm_targets[-1]
                coordinate = 'xyz'[axis-ord('1')]
                assert getattr(goal.position, coordinate) > getattr(before.position, coordinate)+.004
                check_goal(goal)
                print('PASS PTY keyboard axis', chr(axis), 'actual tool and goal', flush=True)
            print('PASS phone paused: independent PTY XYZ control; late phone input ignored', flush=True)
            assert not phone_action('resume')['paused']
            # Exercise the ARPose WebSocket endpoint, not just the web-page API.
            log_key(b'r', 'synced to actual EE pose')
            pump(.3)
            base = current_pose()
            q = base.orientation
            half = math.radians(2)/2
            target = dict(x=q.x*math.cos(half)+q.y*math.sin(half),
                          y=q.y*math.cos(half)-q.x*math.sin(half),
                          z=q.w*math.sin(half)+q.z*math.cos(half),
                          w=q.w*math.cos(half)-q.z*math.sin(half))
            payload = json.dumps(dict(position=dict(x=0., y=0., z=0.),
                                      orientation=target))
            path_count = len(paths)

            async def websocket_trial():
                async with websockets.connect('ws://127.0.0.1:18765') as socket:
                    end = time.monotonic()+2.
                    while time.monotonic() < end:
                        await socket.send(payload)
                        pump(.04)
                        await asyncio.sleep(.01)
                    pump(.1)
                    assert len(paths) > path_count+80
                    check_goal(arm_targets[-1])

            asyncio.run(websocket_trial())
            pump(1.2)
            count, path_count = len(arm_targets), len(paths)
            stopped = dict(joints)
            pump(.5)
            assert len(arm_targets) == count and len(paths) == path_count
            assert max(abs(joints[k]-v) for k, v in stopped.items()) < 1e-4
            print('PASS ARPose WebSocket held pose, goal update and disconnect stop', flush=True)
            phone_action('pause')
            log_key(b'4', '[J0] angle mode')
            log_key(b'1', 'arm mode resumed from actual pose')
            print('PASS phone paused: J0 mode entry/exit remains available', flush=True)
        else:
            phone(0)
            pump(.4)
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
        profile_dir.cleanup()


if __name__ == '__main__':
    main()
