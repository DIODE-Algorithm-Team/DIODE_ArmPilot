"""Record feedback or mock controller commands; safely plan and replay.

No boot-time motion. Execution needs execute_enabled and an explicit run service.
"""
import copy
import json
import math
from pathlib import Path
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from action_msgs.srv import CancelGoal
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import Constraints, JointConstraint, PlanningScene, RobotState, RobotTrajectory
from moveit_msgs.srv import GetMotionPlan, GetPlanningScene, GetStateValidity
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger
from trajectory_msgs.msg import JointTrajectoryPoint

from .recorded_motion import arm_names, load_record, positions, retime, reverse, save_record
from .serial_protocol import JOINT_NAMES


class SemiAutoNode(Node):
    def __init__(self):
        super().__init__('semi_auto')
        self.arm = self.declare_parameter('arm', 'arm1').value
        self.record_source = self.declare_parameter('record_source', 'feedback').value
        self.allow_command_replay = self.declare_parameter('allow_command_replay', False).value
        if self.record_source not in ('feedback', 'servo_command'):
            raise ValueError('record_source must be feedback or servo_command')
        self.names = arm_names(self.arm)
        self.path = Path(self.declare_parameter('recording_file', '').value or f'~/.config/diode_arm_teleop_app/motion_{self.arm}.json').expanduser()
        self.execute_enabled = self.declare_parameter('execute_enabled', False).value
        self.speed = float(self.declare_parameter('speed', .2).value)
        self.acceleration = float(self.declare_parameter('acceleration', .2).value)
        if not (0 < self.speed <= .5 and 0 < self.acceleration <= .5):
            raise ValueError('speed and acceleration must be in (0, 0.5]')
        self.lock = threading.RLock()
        self.feedback = None
        self.recording = None
        self.command_path = None
        self.command_stamp = 0
        self.worker = None
        self.stop_event = threading.Event()
        self.owned = False
        self.executing = False
        self.goal_handle = None
        self.result_future = None
        self.goal_future = None
        self.frozen = None
        self.scene_epoch = 0
        self.validated_scene = 0
        self.scene_signature = None
        self.last_progress = time.monotonic()
        self.saved = None
        self.saved_error = ''
        self.refresh_saved()
        self.phase, self.detail = 'idle', '等待录制或运行；启动不会运动。'
        group = ReentrantCallbackGroup()
        self.create_subscription(JointState, '/joint_states', self.on_joints, qos_profile_sensor_data, callback_group=group)
        if self.record_source == 'servo_command':
            controller = f'/{self.arm}_controller/joint_trajectory'
            self.create_subscription(JointTrajectory, controller, self.on_servo_command,
                                     qos_profile_sensor_data, callback_group=group)
        self.create_subscription(PlanningScene, '/monitored_planning_scene', self.on_scene, 10, callback_group=group)
        self.status_pub = self.create_publisher(String, '~/status', 10)
        self.heartbeat = self.create_publisher(Bool, '/teleop/automation_heartbeat', 1)
        self.gate = self.create_client(SetBool, '/teleop/automation_mode', callback_group=group)
        self.planner = self.create_client(GetMotionPlan, '/plan_kinematic_path', callback_group=group)
        self.validity = self.create_client(GetStateValidity, '/check_state_validity', callback_group=group)
        self.scene = self.create_client(GetPlanningScene, '/get_planning_scene', callback_group=group)
        self.cancel = self.create_client(CancelGoal, '/execute_trajectory/_action/cancel_goal', callback_group=group)
        self.action = ActionClient(self, ExecuteTrajectory, '/execute_trajectory', callback_group=group)
        for name, callback in (('record_start', self.record_start), ('record_stop', self.record_stop),
                               ('preview', self.preview), ('run', self.run_task), ('replay', self.replay), ('stop', self.stop)):
            self.create_service(Trigger, '~/'+name, callback, callback_group=group)
        self.create_timer(.05, self.tick, callback_group=group)
        self.get_logger().info(f'{self.arm}: {self.path}; execute_enabled={self.execute_enabled}; no automatic motion')

    def on_joints(self, msg):
        if len(msg.name) != len(msg.position) or len(set(msg.name)) != len(msg.name):
            return
        age = (self.get_clock().now().nanoseconds - (msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec))/1e9
        if not math.isfinite(age) or not -.05 <= age <= .2:
            return
        source = dict(zip(msg.name, msg.position))
        try:
            q = positions({n: source[n] for n in JOINT_NAMES})
        except (ValueError, KeyError):
            return
        stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        velocity = dict(zip(msg.name, msg.velocity)) if len(msg.velocity) == len(msg.name) else {}
        with self.lock:
            if self.feedback and stamp <= self.feedback['stamp']:
                return
            self.feedback = dict(q=q, v=velocity, stamp=stamp, received=time.monotonic())

    def virtual_positions(self, now, fallback):
        """Sample the mock command reference, linearly between scheduled targets.

        This is a separate virtual state, never a replacement for /joint_states.
        A completed command holds its endpoint until another command arrives.
        Caller holds self.lock.
        """
        path = self.command_path
        if not path:
            return [fallback[n] for n in self.names]
        for (ta, qa), (tb, qb) in zip(path, path[1:]):
            if now < tb:
                u = max(0., min(1., (now-ta)/(tb-ta)))
                return [a+(b-a)*u for a, b in zip(qa, qb)]
        return list(path[-1][1])

    def on_servo_command(self, msg):
        if self.record_source != 'servo_command':
            return
        if tuple(msg.joint_names) != self.names or not 1 <= len(msg.points) <= 1000:
            return
        now = time.monotonic()
        ros_now = self.get_clock().now().nanoseconds/1e9
        stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        base = stamp/1e9 if stamp else ros_now  # zero means start now (controller convention)
        if base-ros_now > .05:
            return
        path, previous = [], -1.
        for point in msg.points:
            t = point.time_from_start.sec + point.time_from_start.nanosec/1e9
            if t < 0 or t <= previous or len(point.positions) != len(self.names):
                return
            if any(values and (len(values) != len(self.names) or
                   any(not math.isfinite(v) for v in values))
                   for values in (point.velocities, point.accelerations, point.effort)):
                return
            try:
                q = positions(dict(zip(self.names, point.positions)), self.names)
            except (ValueError, KeyError):
                return
            path.append((now + (base + t - ros_now), list(q.values())))
            previous = t
        if not 0 < base + previous - ros_now <= .25:
            return  # ignore expired or excessive command horizons
        with self.lock:
            if self.owned:
                return
            if stamp and stamp <= self.command_stamp:
                return
            try:
                sample = self.snapshot()
            except RuntimeError:
                return
            # Keep the same near-feedback bound as the guarded Servo relay.
            if any(abs(q[i]-sample['q'][n]) > .2 for _, q in path
                   for i, n in enumerate(self.names)):
                return
            current = self.virtual_positions(now, sample['q'])
            anchor = (now, current)
            future = []
            for t, q in path:
                if t <= now:
                    anchor = (now, q)
                else:
                    future.append((t, q))
            self.command_path = [anchor] + future
            if stamp:
                self.command_stamp = stamp

    def sample_commands(self, record, sample, now):
        self.check_frozen(sample['q'], record['reference'])
        t = now - record['_start_wall']
        if t > 600 or len(record['points']) >= 12000:
            raise RuntimeError('录制达到 10 分钟/12000 帧上限。')
        previous = record['points'][-1]
        if t - previous['t'] > .25:
            raise RuntimeError('录制采样中断，未覆盖已有文件。')
        if t - previous['t'] <= 1e-6:
            return
        q = self.virtual_positions(now, sample['q'])
        if max(abs(a-b) for a, b in zip(q, previous['positions'])) > .2:
            raise RuntimeError('录制命令关节跳变过大，未覆盖已有文件。')
        record['points'].append(dict(t=t, positions=q))

    def snapshot(self):
        with self.lock:
            value = copy.deepcopy(self.feedback)
        if value is None or time.monotonic()-value['received'] > .2:
            raise RuntimeError('关节反馈超时或不完整，拒绝运动。')
        age = (self.get_clock().now().nanoseconds-value['stamp'])/1e9
        if not -.05 <= age <= .2:
            raise RuntimeError('关节反馈时间戳已失效。')
        return value

    @staticmethod
    def stable_scene_value(value):
        if hasattr(value, 'get_fields_and_field_types'):
            return tuple((name, SemiAutoNode.stable_scene_value(getattr(value, name)))
                         for name in value.get_fields_and_field_types() if name != 'header')
        if isinstance(value, (list, tuple)):
            return tuple(SemiAutoNode.stable_scene_value(item) for item in value)
        if isinstance(value, (bytes, bytearray)):
            return bytes(value)
        return value

    def on_scene(self, msg):
        # MoveIt republishes unchanged full snapshots; detect content changes only.
        signature = tuple(self.stable_scene_value(value) for value in (
            msg.world.collision_objects, msg.world.octomap,
            msg.robot_state.attached_collision_objects,
            msg.allowed_collision_matrix, msg.link_padding, msg.link_scale))
        with self.lock:
            if self.scene_signature is not None and signature != self.scene_signature:
                self.scene_epoch += 1
            self.scene_signature = signature

    def status(self, phase, detail):
        self.phase, self.detail = phase, detail
        self.get_logger().info(f'{phase}: {detail}')

    def tick(self):
        with self.lock:
            if self.owned and time.monotonic()-self.last_progress < .35 and not self.stop_event.is_set():
                self.heartbeat.publish(Bool(data=True))
            if self.recording is not None:
                try:
                    sample = self.snapshot()
                    record = self.recording
                    if record.get('source') == 'servo_command':
                        self.sample_commands(record, sample, time.monotonic())
                    elif sample['stamp'] != record.get('_last'):
                        t = (sample['stamp']-record['_start'])/1e9
                        if t > 600 or len(record['points']) >= 12000:
                            raise RuntimeError('录制达到 10 分钟/12000 帧上限。')
                        if record['points'] and t-record['points'][-1]['t'] > .25:
                            raise RuntimeError('录制期间反馈中断，未覆盖已有文件。')
                        self.check_frozen(sample['q'], record['reference'])
                        point = dict(t=t, positions=[sample['q'][n] for n in self.names])
                        velocity = [sample['v'].get(n, float('nan')) for n in self.names]
                        if all(math.isfinite(v) and abs(v) <= 1 for v in velocity):
                            point['velocities'] = velocity
                        record['points'].append(point); record['_last'] = sample['stamp']
                except Exception as exc:
                    self.recording = None; self.status('record_failed', str(exc))
        with self.lock:
            record = self.recording
            payload = dict(phase=self.phase, detail=self.detail, arm=self.arm, file=str(self.path),
                execute_enabled=self.execute_enabled, record_source=self.record_source,
                exclusive_control=self.owned,
                busy=bool(self.owned or (self.worker and self.worker.is_alive())),
                recording=record is not None, samples=len(record['points']) if record else 0,
                duration=record['points'][-1]['t'] if record else 0.,
                feedback_ready=(self.feedback is not None and time.monotonic()-self.feedback['received'] <= .2),
                ready=(self.gate.service_is_ready() and self.planner.service_is_ready() and
                       self.validity.service_is_ready() and self.scene.service_is_ready() and
                       self.action.server_is_ready()),
                saved=self.saved, saved_error=self.saved_error)
        self.status_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def refresh_saved(self):
        self.saved, self.saved_error = None, ''
        if not self.path.exists():
            return
        try:
            record = load_record(self.path)
            if record['arm'] != self.arm:
                raise ValueError('录制文件属于另一只手臂。')
            self.saved = dict(samples=len(record['points']), duration=record['points'][-1]['t'],
                              source=record.get('source', 'feedback'))
        except Exception as exc:
            self.saved_error = str(exc)

    def check_frozen(self, current, reference):
        for n in JOINT_NAMES:
            tolerance = .001 if 'gripper' in n else .01
            if n not in self.names and abs(current[n]-reference[n]) > tolerance:
                raise RuntimeError(f'{n} 在任务外发生变化，需停止并重新录制/确认。')

    def busy_reason(self):
        if self.recording is not None:
            return '正在录制：请先按 6 保存或按 8 丢弃，再执行其他操作。'
        if self.owned or (self.worker and self.worker.is_alive()):
            return '回放/任务正在执行，键盘暂锁定；可按 8 请求停止并等待状态确认。'
        return '上次任务尚未确认停稳仍保持锁定；请检查急停、反馈和状态后再操作。'

    def record_start(self, request, response):
        try:
            with self.lock:
                if self.owned or (self.worker and self.worker.is_alive()) or self.recording is not None:
                    raise RuntimeError(self.busy_reason())
                sample = self.snapshot()
                now = time.monotonic()
                reference = dict(sample['q'])
                if self.record_source == 'servo_command':
                    reference.update(zip(self.names, self.virtual_positions(now, sample['q'])))
                self.recording = dict(version=1, arm=self.arm, joint_names=list(self.names),
                    source=self.record_source, reference=reference,
                    points=[dict(t=0., positions=[reference[n] for n in self.names])],
                    _start=sample['stamp'], _last=sample['stamp'], _start_wall=now)
                detail = ('正在录制 MoveIt Servo 发给控制器的关节命令（虚拟运动）；'
                          if self.record_source == 'servo_command' else
                          '正在录制实测关节反馈；')
                self.status('recording', detail + '旧文件直到停止保存成功才会替换。')
            response.success, response.message = True, '开始录制。'
        except Exception as exc:
            response.message = str(exc)
        return response

    def record_stop(self, request, response):
        try:
            with self.lock:
                if self.recording is None:
                    raise RuntimeError('当前没有录制；失败录制不会覆盖已有文件。')
                sample = self.snapshot()
                self.check_frozen(sample['q'], self.recording['reference'])
                if self.record_source == 'servo_command':
                    self.sample_commands(self.recording, sample, time.monotonic())
                record = {k: v for k, v in self.recording.items() if not k.startswith('_')}
                start = record['points'][0]['positions']
                if max(abs(value-start[i]) for point in record['points']
                       for i, value in enumerate(point['positions'])) <= 1e-4:
                    raise RuntimeError('没有检测到关节运动，未保存且未覆盖旧文件；请检查 Servo 停止原因和起始位姿后重新录制。')
                save_record(self.path, record)
                self.recording = None
                self.refresh_saved()
                label = '关节命令' if record.get('source') == 'servo_command' else '关节反馈'
                self.status('recorded', f'已保存 {len(record["points"])} 个{label}采样。')
            response.success, response.message = True, str(self.path)
        except Exception as exc:
            with self.lock:
                if self.recording is not None:
                    self.recording = None
                    self.status('record_failed', str(exc))
            response.message = str(exc)
        return response

    def preview(self, request, response):
        return self.start_worker(False, response)

    def run_task(self, request, response):
        if not self.execute_enabled:
            response.message = '执行未启用；可 preview 检查。启动时显式设置 execute_enabled:=true 才能 run。'
            return response
        return self.start_worker(True, response)

    def replay(self, request, response):
        if not self.execute_enabled:
            response.message = '回放未授权：启动时需要显式设置 execute_enabled:=true。'
            return response
        return self.start_worker(True, response, return_to_start=False)

    def start_worker(self, execute, response, return_to_start=True):
        try:
            with self.lock:
                if self.owned or (self.worker and self.worker.is_alive()) or self.recording is not None:
                    raise RuntimeError(self.busy_reason())
                record = load_record(self.path)
                if record['arm'] != self.arm:
                    raise RuntimeError('录制文件属于另一只手臂。')
                if execute:
                    if record.get('source', 'feedback') == 'servo_command' and (
                            self.record_source != 'servo_command' or not self.allow_command_replay):
                        raise RuntimeError('仿真命令录制不能在反馈模式执行；仅限显式授权的 mock 模式。')
                    start = record['points'][0]['positions']
                    if max(abs(value-start[i]) for point in record['points'] for i, value in enumerate(point['positions'])) <= 1e-4:
                        raise RuntimeError('录制文件没有检测到关节运动；请重新录制，并确认所选手臂实际移动后再回放。')
                self.snapshot()
                self.stop_event.clear()
                self.worker = threading.Thread(target=self.cycle, args=(record, execute, return_to_start), daemon=True)
                self.worker.start()
            response.success, response.message = True, '已接受；查看 /semi_auto/status 跟踪完成/失败，不代表已经执行成功。'
        except Exception as exc:
            response.message = str(exc)
        return response

    def stop(self, request, response):
        self.stop_event.set()
        with self.lock:
            if self.recording is not None:
                self.recording = None
                self.status('record_cancelled', '录制已丢弃，旧文件保留。')
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        response.success, response.message = True, '已请求停止；等待状态确认。通信断开时须使用硬件急停。'
        return response

    def check(self):
        self.last_progress = time.monotonic()
        if self.stop_event.is_set() or not rclpy.ok():
            raise RuntimeError('用户停止或节点退出。')
        if self.frozen is not None:
            self.check_frozen(self.snapshot()['q'], self.frozen)
        if self.executing and self.scene_epoch != self.validated_scene:
            raise RuntimeError('执行期间碰撞场景发生变化，停止，不自动绕行或返回。')

    def wait(self, future, timeout=5., guarded=True):
        end = time.monotonic()+timeout
        event = threading.Event()
        future.add_done_callback(lambda _: event.set())
        while not future.done():
            if guarded:
                self.check()
            if time.monotonic() >= end:
                raise RuntimeError('ROS 请求超时。')
            event.wait(.025)
        if guarded:
            self.check()
        return future.result()

    def call(self, client, request, timeout=5., guarded=True):
        end = time.monotonic()+3.
        while not client.wait_for_service(timeout_sec=.1):
            if guarded:
                self.check()
            if time.monotonic() >= end:
                raise RuntimeError(f'服务不可用：{client.srv_name}')
        return self.wait(client.call_async(request), timeout, guarded)

    def robot_state(self, q):
        state = copy.deepcopy(self.scene_state)
        state.joint_state.name = list(q)
        state.joint_state.position = list(q.values())
        state.joint_state.velocity = []
        state.joint_state.effort = []
        state.joint_state.header.stamp = self.get_clock().now().to_msg()
        state.is_diff = False
        return state

    def plan_approach(self, initial, target):
        start_positions = [initial[n] for n in self.names]
        if max(abs(a-b) for a, b in zip(start_positions, target)) <= .001:
            # MoveIt legitimately returns a single point for an already-reached goal.
            # Represent the zero-distance approach as a short stationary path instead.
            return retime([dict(t=0., positions=start_positions),
                           dict(t=.02, positions=start_positions)], self.speed, self.acceleration)
        request = GetMotionPlan.Request()
        plan = request.motion_plan_request
        plan.group_name = self.arm
        plan.start_state = self.robot_state(initial)
        plan.allowed_planning_time = 5.
        plan.num_planning_attempts = 3
        plan.max_velocity_scaling_factor = self.speed
        plan.max_acceleration_scaling_factor = self.acceleration
        constraint = Constraints()
        constraint.joint_constraints = [JointConstraint(joint_name=n, position=p,
            tolerance_above=1e-5, tolerance_below=1e-5, weight=1.) for n, p in zip(self.names, target)]
        plan.goal_constraints = [constraint]
        response = self.call(self.planner, request, 12.).motion_plan_response
        if response.error_code.val != 1:
            raise RuntimeError(f'接入路径规划失败：{response.error_code.val}')
        trajectory = response.trajectory.joint_trajectory
        if (set(trajectory.joint_names) != set(self.names) or len(trajectory.joint_names) != 7 or
                not 2 <= len(trajectory.points) <= 10000 or response.trajectory.multi_dof_joint_trajectory.points):
            raise RuntimeError('规划器返回的轨迹格式异常。')
        order = [trajectory.joint_names.index(n) for n in self.names]
        points = []
        for p in trajectory.points:
            if len(p.positions) != 7:
                raise RuntimeError('规划器返回的关节数量异常。')
            t = p.time_from_start.sec+p.time_from_start.nanosec/1e9
            values = [p.positions[i] for i in order]
            positions(dict(zip(self.names, values)), self.names)
            if not math.isfinite(t) or t < 0 or (points and t <= points[-1]['t']):
                raise RuntimeError('规划器时间戳异常。')
            if points and max(abs(a-b) for a, b in zip(points[-1]['positions'], values)) > .2:
                raise RuntimeError('规划路径关节跳变过大。')
            points.append(dict(t=t, positions=values))
        if max(abs(initial[n]-p) for n, p in zip(self.names, points[0]['positions'])) > .01:
            raise RuntimeError('规划起点与真实反馈不符。')
        if max(abs(a-b) for a, b in zip(target, points[-1]['positions'])) > .001:
            raise RuntimeError('规划终点未到录制起点。')
        return retime(points, self.speed, self.acceleration)

    def validate_path(self, points, reference):
        epoch = self.scene_epoch
        previous = None
        for p in points:
            self.check()
            if self.scene_epoch != epoch:
                raise RuntimeError('检查期间碰撞场景变化，请重试。')
            q = dict(reference, **dict(zip(self.names, p['positions'])))
            positions(q)
            if previous == p['positions']:
                continue
            request = GetStateValidity.Request()
            request.group_name = ''  # Validate the entire robot, including the other arm.
            request.robot_state = self.robot_state(q)
            if not self.call(self.validity, request).valid:
                raise RuntimeError('轨迹碰撞检查失败；不执行、不自动跳过。')
            previous = p['positions']
        self.validated_scene = epoch

    def execute_path(self, label, points, reference):
        self.status(label, '重新校验碰撞后执行；随时可请求 stop。')
        self.validate_path(points, reference)
        current = self.snapshot()['q']
        if max(abs(current[n]-v) for n, v in zip(self.names, points[0]['positions'])) > .01:
            raise RuntimeError('当前位置偏离本段起点，不拼接、不跳转。')
        goal = ExecuteTrajectory.Goal()
        goal.controller_names = [self.arm+'_controller']
        goal.trajectory.joint_trajectory.joint_names = list(self.names)
        for p in points:
            point = JointTrajectoryPoint()
            point.positions = list(p['positions'])
            point.velocities = list(p['velocities'])
            point.accelerations = list(p['accelerations'])
            nanos = round(p['t']*1e9)
            point.time_from_start.sec, point.time_from_start.nanosec = divmod(nanos, 10**9)
            goal.trajectory.joint_trajectory.points.append(point)
        if not self.action.wait_for_server(timeout_sec=.1):
            raise RuntimeError('MoveIt 执行服务不可用。')
        self.executing = True
        self.goal_future = self.action.send_goal_async(goal)
        self.goal_handle = self.wait(self.goal_future)
        if not self.goal_handle.accepted:
            self.executing = False
            raise RuntimeError('MoveIt 拒绝执行。')
        self.result_future = self.goal_handle.get_result_async()
        result = self.wait(self.result_future, points[-1]['t']+15.)
        self.executing = False
        if result.status != 4 or result.result.error_code.val != 1:
            raise RuntimeError(f'执行未成功：{result.status}/{result.result.error_code.val}')
        current = self.snapshot()['q']
        if max(abs(current[n]-v) for n, v in zip(self.names, points[-1]['positions'])) > .01:
            raise RuntimeError('反馈未到本段终点；中止，不继续下一段。')
        self.goal_handle = self.result_future = self.goal_future = None

    def cancel_execution(self):
        if self.goal_future is not None and self.goal_handle is None:
            self.goal_handle = self.wait(self.goal_future, 5., guarded=False)
        if self.goal_handle is not None and self.goal_handle.accepted:
            self.wait(self.goal_handle.cancel_goal_async(), 3., guarded=False)
            if self.result_future is None:
                self.result_future = self.goal_handle.get_result_async()
            self.wait(self.result_future, 5., guarded=False)
        self.executing = False
        # A terminal action result alone is not proof that the robot has stopped.
        previous = self.snapshot()['q']
        end, quiet = time.monotonic()+3., 0
        while time.monotonic() < end:
            time.sleep(.05)
            current = self.snapshot()['q']
            quiet = quiet+1 if all(abs(current[n]-previous[n]) < .0005 for n in JOINT_NAMES) else 0
            if quiet >= 4:
                return
            previous = current
        raise RuntimeError('未确认停稳，遥控继续锁定。')

    def cycle(self, record, execute, return_to_start=True):
        safe_release = False
        try:
            self.status('acquiring', '获取独占控制权；键盘、手机和 J0 暂不可操作。')
            # Servo construction can advertise this service before its executor spins.
            # Resolve ownership even if stop arrives while the acquisition is pending.
            result = self.call(self.gate, SetBool.Request(data=True), timeout=30., guarded=False)
            if not result.success:
                raise RuntimeError(result.message)
            with self.lock:
                self.owned = True
                self.command_path = None  # execution now follows measured feedback
                self.command_stamp = 0
            self.last_progress = time.monotonic()
            self.heartbeat.publish(Bool(data=True))
            self.check()
            initial = self.snapshot()['q']
            self.check_frozen(initial, record['reference'])
            self.frozen = dict(initial)
            request = GetPlanningScene.Request()
            request.components.components = 2 | 4
            self.scene_state = self.call(self.scene, request).scene.robot_state
            self.status('planning', '从本次反馈起点规划到录制起点。')
            approach = self.plan_approach(initial, record['points'][0]['positions'])
            playback = retime(record['points'], self.speed, self.acceleration)
            if approach[-1]['t']+playback[-1]['t'] > 1800:
                raise RuntimeError('单程超过 30 分钟，拒绝运行。')
            self.status('validating', '检查接入路径和录制轨迹的全机器人碰撞。')
            self.validate_path(approach, initial)
            self.validate_path(playback, initial)
            if execute:
                stages = [('approach', approach), ('playback', playback)]
                if return_to_start:
                    stages += [('reverse_playback', reverse(playback)), ('reverse_approach', reverse(approach))]
                for label, path in stages:
                    self.check()
                    self.execute_path(label, path, initial)
                current = self.snapshot()['q']
                if return_to_start and max(abs(current[n]-initial[n]) for n in JOINT_NAMES) > .01:
                    raise RuntimeError('未回到本次任务起点。')
            self.cancel_execution()
            safe_release = True
            self.status('done' if execute else 'preview_ok', ('已原路返回本次任务起点。' if return_to_start else '回放一次完成，停在录制终点；不会自动重复。') if execute else '预检通过，未发送运动指令；run 会重新读取、规划并检查。')
        except Exception as exc:
            requested_stop = self.stop_event.is_set()
            self.stop_event.set()
            self.status('stopped' if requested_stop else 'failed', str(exc))
            if self.owned:
                try:
                    self.cancel_execution()
                    safe_release = True
                except Exception as stop_error:
                    self.status('locked_fault', str(stop_error)+' 请检查急停和反馈，确认停稳后人工解锁。')
        finally:
            self.frozen = None
            if self.owned and safe_release:
                try:
                    result = self.call(self.gate, SetBool.Request(data=False), guarded=False)
                    if not result.success:
                        raise RuntimeError(result.message)
                    self.owned = False
                except Exception as exc:
                    self.status('locked_fault', '控制权未释放：'+str(exc))
            self.goal_handle = self.goal_future = self.result_future = None


def main(args=None):
    rclpy.init(args=args)
    node = SemiAutoNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_event.set()
        if node.worker and node.worker.is_alive():
            node.worker.join(timeout=2.)
        executor.shutdown(timeout_sec=2.)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
