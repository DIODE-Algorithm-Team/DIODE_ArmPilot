"""Manual integration check against an already-running isolated mock demo.

Usage: ROS_DOMAIN_ID=49 python3 src/robot_moveit_core/test/check_cartesian_teleop.py
Never run against real hardware: this script sends motion goals.
"""
import math
import os
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose
from rcl_interfaces.msg import Log
from sensor_msgs.msg import JointState
import tf2_ros


def qmul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return [aw*bx+ax*bw+ay*bz-az*by,
            aw*by-ax*bz+ay*bw+az*bx,
            aw*bz+ax*by-ay*bx+az*bw,
            aw*bw-ax*bx-ay*by-az*bz]


def distance(a, b):
    return math.sqrt(sum((x-y)**2 for x, y in zip(a, b)))


def angle(a, b):
    return 2*math.acos(min(1., abs(sum(x*y for x, y in zip(a, b)))))


def main():
    if os.environ.get('ROS_DOMAIN_ID') not in ('48', '49'):
        raise RuntimeError('Use a dedicated mock simulation in ROS_DOMAIN_ID=48 or 49')
    rclpy.init()
    node = Node('cartesian_teleop_integration_check')
    buffer = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(buffer, node)
    pub = node.create_publisher(Pose, '/arm0/targetpose', 1)
    logs, joints = [], {}

    def joint_callback(msg):
        joints.update(zip(msg.name, msg.position))

    log_sub = node.create_subscription(Log, '/rosout', logs.append, 100)
    joint_sub = node.create_subscription(JointState, '/joint_states', joint_callback, 10)

    def pump(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=min(.05, end-time.monotonic()))

    def current():
        tf = buffer.lookup_transform('base_link', 'A1_J7', rclpy.time.Time())
        t, q = tf.transform.translation, tf.transform.rotation
        return [t.x, t.y, t.z], [q.x, q.y, q.z, q.w]

    deadline = time.monotonic() + 30
    while time.monotonic() < deadline:
        pump(.1)
        try:
            initial = current()
            if pub.get_subscription_count() and joints:
                break
        except Exception:
            pass
    else:
        raise RuntimeError('Mock simulation / teleop executor not ready')

    successes = []

    def send(label, p, q, expect_success=True):
        pump(.2)
        first = len(logs)
        start = {name: value for name, value in joints.items() if name.startswith('A1_J')}
        previous = dict(start)
        travel = {name: 0. for name in start}
        excursion = {name: 0. for name in start}
        before = current()
        goal = Pose()
        goal.position.x, goal.position.y, goal.position.z = p
        goal.orientation.x, goal.orientation.y, goal.orientation.z, goal.orientation.w = q
        pub.publish(goal)
        deadline = time.monotonic() + 12
        success = False
        while time.monotonic() < deadline:
            pump(.05)
            for name in start:
                value = joints[name]
                excursion[name] = max(excursion[name], abs(value-start[name]))
                travel[name] += abs(value-previous[name])
                previous[name] = value
            messages = [log.msg for log in logs[first:] if log.name == 'hello_moveit_arm0']
            success = 'Execution succeeded.' in messages or 'Target already reached; no motion needed' in messages
            if success:
                break
            if any('no motion' in message.lower() or 'NO partial' in message for message in messages):
                # Allow bounded PTP recovery after the Cartesian warning.
                if any('Cartesian path incomplete' in message for message in messages):
                    if any('no nearby' in message.lower() or 'rejected' in message.lower() or
                           'local PTP path failed' in message for message in messages):
                        break
                else:
                    break
        pump(.15)
        after = current()
        metrics = dict(position_error_mm=distance(after[0], p)*1000,
                       rotation_error_deg=math.degrees(angle(after[1], q)),
                       max_joint_excursion_deg=math.degrees(max(excursion.values())),
                       max_joint_travel_deg=math.degrees(max(travel.values())))
        print(label, 'SUCCESS' if success else 'REJECTED', metrics, flush=True)
        if expect_success:
            assert success, '\n'.join(messages)
            assert metrics['position_error_mm'] < 1.5, metrics
            assert metrics['rotation_error_deg'] < 0.7, metrics
            assert max(excursion.values()) < 1.01, metrics
            assert max(travel.values()) < 1.22, metrics
            successes.append(label)
        else:
            assert not success, 'Invalid/oversize target was executed'
            assert distance(before[0], after[0]) < .0002
            assert angle(before[1], after[1]) < .001
            assert max(excursion.values()) < .001
        return after

    try:
        print('START', initial, flush=True)
        # Establish a slightly bent start if launched from the default extension.
        p, q = initial
        if p[0] < -0.56:
            bent = list(p)
            bent[0] += .03
            p, q = send('leave_initial_extension', bent, q)
        # Check small translations in each direction from this reference.
        for axis in range(3):
            target = list(p)
            target[axis] += .005
            send(f'axis{axis}_plus_5mm', target, q)
            send(f'axis{axis}_return', p, q)
        for axis in range(3):
            delta = [0., 0., 0., math.cos(math.radians(5)/2)]
            delta[axis] = math.sin(math.radians(5)/2)
            send(f'local_axis{axis}_plus_5deg', p, qmul(q, delta))
            send(f'local_axis{axis}_return', p, q)
        send('reject_oversize_translation', [p[0]+.20, p[1], p[2]], q, False)
        delta = [math.sin(math.radians(60)/2), 0., 0., math.cos(math.radians(60)/2)]
        send('reject_oversize_rotation', p, qmul(q, delta), False)
        # A goal back at the original fully extended pose is allowed; 20mm beyond
        # it is not attainable with the same orientation and a fixed shoulder.
        extended = list(p)
        extended[0] = -0.570765329205879
        send('return_to_extension', extended, q)
        outside = list(extended)
        outside[0] -= .02
        send('reject_beyond_extension', outside, q, False)
        print(f'PASS: {len(successes)} executed goals and 3 no-motion rejections', flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
