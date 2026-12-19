"""Drive actual Servo against ROS_DOMAIN_ID=49 mock only; never real hardware."""
import argparse
import copy
import math
import os
import time

import rclpy
import tf2_ros
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, ServoStatus
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectory
from visualization_msgs.srv import GetInteractiveMarkers


def prepare_mock_arm(n, joints, wait, call, pump, arm='arm1'):
    prefix = 'A2_J' if arm == 'arm1' else 'A1_J'
    names = [prefix + str(i) for i in range(1, 8)]
    # A test-only, collision-checked PTP from extension into a bent posture.
    safe_seed = [1.12419, 1.24349, .380639, 1.30339, .175921, -.580215, 1.05293]
    if max(abs(joints[k]-v) for k, v in zip(names, safe_seed)) < .02:
        return
    from moveit_msgs.srv import GetStateValidity
    validator = n.create_client(GetStateValidity, '/check_state_validity')
    best = None
    candidates = [safe_seed]
    for values in candidates:
        req = GetStateValidity.Request()
        req.group_name = arm
        values = dict(zip(names, values))
        full = dict(joints, **values)
        req.robot_state.joint_state.name = list(full)
        req.robot_state.joint_state.position = list(full.values())
        req.robot_state.is_diff = True
        cost = max(abs(values[k]-joints[k]) for k in names)
        if cost < 1.5 and call(validator, req).valid:
            best = cost, values
            break
    assert best, 'No bounded collision-free preparation posture'
    action = ActionClient(n, MoveGroup, '/move_action')
    assert action.wait_for_server(timeout_sec=5)
    goal = MoveGroup.Goal()
    req = goal.request
    req.group_name, req.pipeline_id, req.planner_id = arm, 'pilz_industrial_motion_planner', 'PTP'
    req.allowed_planning_time = 3.
    req.max_velocity_scaling_factor = req.max_acceleration_scaling_factor = .15
    req.start_state.joint_state.name = list(joints)
    req.start_state.joint_state.position = list(joints.values())
    cons = Constraints()
    cons.joint_constraints = [JointConstraint(joint_name=k, position=best[1][k],
        tolerance_above=1e-5, tolerance_below=1e-5, weight=1.) for k in names]
    req.goal_constraints = [cons]
    future = action.send_goal_async(goal)
    wait(future.done)
    handle = future.result()
    assert handle.accepted
    result = handle.get_result_async()
    wait(result.done, 40)
    assert result.result().result.error_code.val == 1
    pump(.5)
    print('PASS collision-checked bent mock preparation', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--arm', choices=['arm0', 'arm1'], default='arm1')
    parser.add_argument('--require-rviz', action='store_true')
    options = parser.parse_args()
    arm = options.arm
    prefix = 'A2_J' if arm == 'arm1' else 'A1_J'
    link = prefix+'7'
    if os.environ.get('ROS_DOMAIN_ID') != '49':
        raise RuntimeError('Requires isolated mock domain 49')
    rclpy.init()
    n = Node('servo_teleop_regression')
    joints, paths, statuses = {}, [], []
    subs = [
        n.create_subscription(JointState, '/joint_states',
                              lambda m: joints.update(zip(m.name, m.position)), 30),
        n.create_subscription(JointTrajectory, f'/{arm}_controller/joint_trajectory',
                              lambda m: paths.append((time.monotonic(), m)), 100),
        n.create_subscription(ServoStatus, f'/servo_{arm}/status',
                              lambda m: statuses.append(m.code), 100),
    ]
    buffer = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(buffer, n)
    pub = n.create_publisher(Pose, f'/{arm}/targetpose', 1)
    j0pub = n.create_publisher(Float64, '/j0/target_angle', 1)
    mode = n.create_client(SetBool, '/teleop/j0_mode')
    names = [prefix + str(i) for i in range(1, 8)]
    markers = n.create_client(GetInteractiveMarkers,
        '/rviz_moveit_motion_planning_display/robot_interaction_interactive_marker_topic/get_interactive_markers')

    def pump(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(n, timeout_sec=.005)

    def wait(predicate, seconds=10):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            pump(.02)
            if predicate():
                return
        raise AssertionError('Timed out waiting for mock response')

    def call(client, request):
        assert client.wait_for_service(timeout_sec=5)
        f = client.call_async(request)
        wait(f.done)
        return f.result()

    def current():
        t = buffer.lookup_transform('base_link', link, rclpy.time.Time()).transform
        p = Pose()
        p.position.x, p.position.y, p.position.z = t.translation.x, t.translation.y, t.translation.z
        p.orientation = t.rotation
        return p

    def errors(a, b):
        p, q = a.position, b.position
        qa, qb = a.orientation, b.orientation
        dot = abs(qa.x*qb.x + qa.y*qb.y + qa.z*qb.z + qa.w*qb.w)
        return math.dist([p.x, p.y, p.z], [q.x, q.y, q.z]), 2*math.acos(min(1., dot))

    def track(goal, seconds=2, hz=5):
        start = time.monotonic()
        while time.monotonic() - start < seconds:
            pub.publish(goal)
            pump(1/hz)
        return errors(current(), goal)

    try:
        params = n.create_client(GetParameters, '/robot_state_publisher/get_parameters')
        desc = call(params, GetParameters.Request(names=['robot_description'])).values[0].string_value
        if 'mock_components/GenericSystem' not in desc:
            raise RuntimeError('Not mock hardware')
        wait(lambda: len(joints) >= 17 and pub.get_subscription_count() > 0)
        pump(.5)
        assert call(mode, SetBool.Request(data=False)).success
        prepare_mock_arm(n, joints, wait, call, pump, arm)
        for axis in 'xyz':
            goal = current()
            setattr(goal.position, axis, getattr(goal.position, axis)+.005)
            paths.clear()
            pe, ae = track(goal)
            assert pe < .0015 and ae < .015, (axis, pe, ae, set(statuses))
            assert len(paths) > 80, (axis, len(paths), set(statuses))
            times = [t for t, _ in paths]
            rate = (len(times)-1)/(times[-1]-times[0])
            assert rate > 60, rate
            if options.require_rviz:
                response = call(markers, GetInteractiveMarkers.Request())
                marker = next(m for m in response.markers if m.name == 'EE:goal_'+link)
                marker_pe, marker_ae = errors(marker.pose, goal)
                assert marker_pe < .0015 and marker_ae < .015, (axis, marker_pe, marker_ae)
                print('PASS actual RViz interactive goal', axis, flush=True)
            print('PASS', axis, '5 mm: error_mm=', round(pe*1000, 3), 'controller_hz=', round(rate, 1), flush=True)
        ref = current()
        goal = copy.deepcopy(ref)
        q = ref.orientation
        a = math.radians(5)/2
        goal.orientation.x = q.x*math.cos(a)+q.y*math.sin(a)
        goal.orientation.y = q.y*math.cos(a)-q.x*math.sin(a)
        goal.orientation.z = q.w*math.sin(a)+q.z*math.cos(a)
        goal.orientation.w = q.w*math.cos(a)-q.z*math.sin(a)
        pe, ae = track(goal)
        assert pe < .0015 and ae < .015, (pe, ae, set(statuses))
        if options.require_rviz:
            response = call(markers, GetInteractiveMarkers.Request())
            marker = next(m for m in response.markers if m.name == 'EE:goal_'+link)
            assert errors(marker.pose, goal)[1] < .015
            print('PASS actual RViz interactive goal rotation', flush=True)
        print('PASS phone-like yaw: error_deg=', round(math.degrees(ae), 3), flush=True)
        # Change the target faster than whole planned trajectories could execute.
        paths.clear()
        start = time.monotonic()
        while time.monotonic()-start < 3:
            t = time.monotonic()-start
            g = copy.deepcopy(goal)
            g.position.y += .006*math.sin(t*3)
            pub.publish(g)
            pump(.05)
        assert len(paths) > 180, len(paths)
        print('PASS latest-target 20 Hz input / continuous controller output:', len(paths), flush=True)
        busy = call(mode, SetBool.Request(data=True))
        assert not busy.success, 'J0 entered while arm stream active'
        pump(.75)
        stopped = {k: joints[k] for k in names}
        path_count = len(paths)
        pump(.35)
        assert max(abs(joints[k]-v) for k, v in stopped.items()) < 1e-4
        assert len(paths) == path_count, 'Controller stream did not expire'
        print('PASS input expiry: arm stationary and stream stopped; J0 busy gate', flush=True)
        before = dict(joints)
        for invalid in [float('nan'), 10.]:
            g = current()
            g.position.x = invalid
            pub.publish(g)
            pump(.4)
            assert max(abs(joints[k]-before[k]) for k in names) < 1e-4
        print('PASS NaN and gross position jump rejected', flush=True)
        pump(.5)
        assert call(mode, SetBool.Request(data=True)).success
        before = dict(joints)
        g = current()
        g.position.y += .01
        pub.publish(g)
        j0pub.publish(Float64(data=.0174532925199433))
        wait(lambda: abs(joints['J0']-.0174532925199433) < .001, 12)
        pump(.7)
        assert max(abs(joints[k]-before[k]) for k in names) < 1e-5
        j0pub.publish(Float64(data=0.))
        wait(lambda: abs(joints['J0']) < .001, 12)
        pump(.7)
        assert call(mode, SetBool.Request(data=False)).success
        count = len(paths)
        pump(.5)
        assert len(paths) == count, 'Old arm target replayed after mode change'
        print('PASS J0 motion, arm exclusion, and epoch reset', flush=True)
        print('PASS Servo mock regression', flush=True)
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
