"""ARPose(手机 App) -> ROS 2 遥操作桥接节点。

ARPose App (https://github.com/cake-lab/ARPose) 是 WebSocket **客户端**：
在手机上标定 AR 原点后，它把相对原点的 6DoF 目标位姿持续发到
    ws://<本机 IP>:8765
消息格式（注意四元数 qx/qy/qz/qw 嵌在 position 里）：

    {"position": {"x":..., "y":..., "z":..., "qx":..., "qy":..., "qz":..., "qw":...},
     "gripper": 0.0,
     "capture_timestamp": 1700000000.123456}

本节点做四件事：
  1. 在 8765 端口起 WebSocket 服务端，接收手机发来的目标位姿；
  2. 转成 geometry_msgs/PoseStamped 发布到 /ar_teleop_target_pose；
  3. 把 gripper(0~1) 转发到 /ar_teleop_gripper；
  4. 用 TF 读出末端当前位姿，按 App 要求的 "robot_state" JSON 回传给手机
     （App 按下 clutch 时用它锁存当前位姿；不回传会导致第一次按 clutch 时跳变）。

可选：把目标位姿再发布一份 geometry_msgs/Pose 到 /arm1/targetpose（默认右臂），
用于配合 robot_moveit_core 里的 hello_moveit 节点（它收 Pose 后由 Servo 连续跟随）。
这一路默认限速 5Hz 并有位移/姿态死区，不等待手机停稳。

两种操作模式（参数 teleop_mode）：
  ar       （默认）手机位姿直接作为末端目标位姿；
  keyboard 手机只提供姿态（四元数），末端位置由电脑键盘控制：
           1/2/3 选 X/Y/Z 轴，←/→ 减小/增大当前轴，
           s 循环步长，p 打印状态，Ctrl-C 退出。
           位置起点优先取 TF 里末端当前位姿，取不到用 keyboard_start_*。
           该模式需要在一个真实终端里运行（节点会打开 /dev/tty）。

keyboard 模式默认还会起一个 HTTPS 页面（web_ui，默认在 keyboard 模式下开启）：
手机不需要装任何 App，浏览器打开
    https://<本机 IP>:8443/
接受一次自签名证书警告，点“开始”，页面用手机的姿态传感器
（deviceorientation）持续把姿态发给本节点，位置仍然由键盘调。
页面与姿态数据都走同一个 HTTPS 源，不需要额外端口/证书配置。

注意：App 里设置的 Home 位姿和各轴上下限都是“机器人坐标系”的绝对量，
必须和本节点 frame_id（默认 base_link）一致。
"""

import asyncio
import http.server
import json
import math
import os
import select
import socket
import ssl
import subprocess
import threading
import time
import termios
import tty

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose, PoseStamped
from std_msgs.msg import Bool, Float32, Float64, String
from std_srvs.srv import SetBool
from sensor_msgs.msg import JointState
from rclpy.qos import QoSProfile, DurabilityPolicy
import tf2_ros

# websockets >= 13 用新 API；10.x / 12.x 用旧 API
try:  # pragma: no cover - depends on installed version
    from websockets.asyncio.server import serve as ws_serve
except ImportError:  # pragma: no cover
    from websockets.server import serve as ws_serve


# ---------------- 四元数小工具（Hamilton 乘法） ----------------
def _quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return [
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ]


def _quat_inv(q):
    return [-q[0], -q[1], -q[2], q[3]]


def _quat_norm(q):
    n = math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3])
    if n < 1e-9:
        return [0.0, 0.0, 0.0, 1.0]
    return [q[0] / n, q[1] / n, q[2] / n, q[3] / n]


# The web UI and pure calibration math live separately from ROS callbacks.
from .imu_web import WEB_PAGE as _WEB_PAGE
from .imu_calibration import ImuCalibration, inverse, multiply, quaternion
from .imu_profiles import CalibrationProfiles
from .motion_web import MotionWebBridge


class _WebHandler(http.server.BaseHTTPRequestHandler):
    """只服务一个页面 + 一个 POST /pose。"""
    node = None
    protocol_version = 'HTTP/1.1'   # 复用连接，避免 30Hz 下反复 TLS 握手

    def _json(self, code, value):
        body = json.dumps(value, allow_nan=False).encode('utf-8')
        self.send_response(code)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path in ('/', '/index.html'):
            body = _WEB_PAGE.encode('utf-8')
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)
        elif self.path == '/motion' and self.node is not None:
            self._json(200, self.node._motion_web.status())
        elif self.path == '/imu_calibration'  and self.node is not None:
            self._json(200, self.node._imu_status())
        else:
            self._json(404, dict(error='Not found'))

    def do_POST(self):
        if self.path not in ('/pose', '/imu_calibration', '/motion'):
            self._json(404, dict(error='Not found'))
            return
        try:
            length = int(self.headers.get('Content-Length', '0'))
            if not 0 < length <= 65536:
                self._json(400, dict(error='请求大小无效'))
                self.close_connection = True
                return
            raw = self.rfile.read(length)
            if self.node is None:
                raise ValueError('遥操作节点尚未就绪')
            if self.path == '/motion':
                self._json(200, self.node._motion_web.command(json.loads(raw)))
            elif self.path == '/imu_calibration':
                result = self.node._handle_imu_calibration(json.loads(raw))
                self._json(200, result)
            else:
                self.node._handle_web_pose(raw)
                self.send_response(204)
                self.send_header('Content-Length', '0')
                self.end_headers()
        except (ValueError, KeyError, TypeError) as exc:
            self._json(400, dict(error=str(exc)))
        except Exception:  # Internal details stay in node logs, not the web response.
            self._json(500, dict(error='节点处理失败，请检查终端日志'))

    def log_message(self, *args):  # 不刷屏
        pass


class _WebServer(http.server.ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def handle_error(self, request, client_address):  # TLS 握手失败不打印 traceback
        pass


class ArTeleopNode(Node):
    def __init__(self):
        super().__init__('ar_teleop_node')

        # ---------------- 参数 ----------------
        self.host = self.declare_parameter('host', '0.0.0.0').value  # 0.0.0.0是通配网址
        self.port = int(self.declare_parameter('port', 8765).value)

        self.frame_id = self.declare_parameter('frame_id', 'base_link').value
        pose_topic = self.declare_parameter(
            'pose_topic', '/ar_teleop_target_pose').value
        gripper_topic = self.declare_parameter(
            'gripper_topic', '/ar_teleop_gripper').value

        # 给 hello_moveit 用的 Pose 桥接
        self.publish_moveit_target = bool(
            self.declare_parameter('publish_moveit_target', True).value)
        self.arm = str(self.declare_parameter('arm', 'arm1').value)
        if self.arm not in ('arm0', 'arm1'):
            raise ValueError('arm must be arm0 (left) or arm1 (right)')
        self.arm_label = '右臂' if self.arm == 'arm1' else '左臂'
        # Legacy explicit topic selection still infers the matching TF link.
        moveit_topic = self.declare_parameter(
            'moveit_target_topic', '/' + self.arm + '/targetpose').value
        if moveit_topic in ('/arm0/targetpose', '/arm1/targetpose'):
            self.arm = moveit_topic.split('/')[1]
            self.arm_label = '右臂' if self.arm == 'arm1' else '左臂'
        self.moveit_topic = moveit_topic
        self.moveit_rate = max(
            0.05, float(self.declare_parameter('moveit_target_rate', 5.0).value))
        self.moveit_settle_time = max(
            0.0, float(self.declare_parameter('moveit_target_settle_time', 0.0).value))
        self.moveit_min_translation = float(
            self.declare_parameter('moveit_target_min_translation', 0.005).value)
        self.moveit_min_rotation = float(
            self.declare_parameter('moveit_target_min_rotation', 0.0174532925199433).value)

        # 发布 / 回传频率
        self.publish_rate = max(
            1.0, float(self.declare_parameter('publish_rate', 30.0).value))
        self.robot_state_rate = max(
            1.0, float(self.declare_parameter('robot_state_rate', 20.0).value))
        self.robot_state_link = self.declare_parameter(
            'robot_state_link', 'A2_J7' if self.arm == 'arm1' else 'A1_J7').value

        # ---------------- 操作模式 ----------------
        # ar: 手机位姿直接作为目标；keyboard: 手机只给姿态，位置由键盘调
        mode = str(self.declare_parameter('teleop_mode', 'ar').value).lower()
        if mode not in ('ar', 'keyboard'):
            self.get_logger().warn(
                f"Unknown teleop_mode '{mode}', falling back to 'ar'")
            mode = 'ar'
        self.teleop_mode = mode

        side = 1.0 if self.arm == 'arm1' else -1.0
        # Mirrored default work boxes; explicit parameters still override them.
        self.kb_start = [
            float(self.declare_parameter('keyboard_start_x', side * 0.40).value),
            float(self.declare_parameter('keyboard_start_y', 0.0).value),
            float(self.declare_parameter('keyboard_start_z', 1.20).value),
        ]
        self.kb_min = [
            float(self.declare_parameter('keyboard_min_x', 0.0 if self.arm == 'arm1' else -0.65).value),
            float(self.declare_parameter('keyboard_min_y', -0.35).value),
            float(self.declare_parameter('keyboard_min_z', 1.05).value),
        ]
        self.kb_max = [
            float(self.declare_parameter('keyboard_max_x', 0.65 if self.arm == 'arm1' else 0.0).value),
            float(self.declare_parameter('keyboard_max_y', 0.30).value),
            float(self.declare_parameter('keyboard_max_z', 1.75).value),
        ]
        self.kb_step = abs(float(
            self.declare_parameter('keyboard_step', 0.01).value))

        # ---------------- Web 页面（不装 App） ----------------
        default_web = (self.teleop_mode == 'keyboard')
        self.web_ui = bool(self.declare_parameter('web_ui', default_web).value)
        self.web_port = int(self.declare_parameter('web_port', 8443).value)
        self.web_cert_dir = str(self.declare_parameter(
            'web_cert_dir',
            os.path.expanduser('~/.cache/ar_teleop_web')).value)
        self.web_cert_regen = bool(
            self.declare_parameter('web_cert_regen', False).value)
        # 手机设备坐标系 -> 机器人坐标系的固定旋转（默认沿用 ARPose 的映射）
        self.web_map = _quat_norm([
            float(self.declare_parameter(
                'web_orientation_map_qx', 0.7071067811865476).value),
            float(self.declare_parameter(
                'web_orientation_map_qy', 0.0).value),
            float(self.declare_parameter(
                'web_orientation_map_qz', -0.7071067811865476).value),
            float(self.declare_parameter(
                'web_orientation_map_qw', 0.0).value),
        ])

        # ---------------- 发布者 ----------------
        self.pose_pub = self.create_publisher(PoseStamped, pose_topic, 10)
        self.gripper_pub = self.create_publisher(Float32, gripper_topic, 10)
        self.moveit_pub = None
        if self.publish_moveit_target:
            self.moveit_pub = self.create_publisher(Pose, moveit_topic, 10)

        # 末端当前位姿（给 App 回传 robot_state 用）
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # ---------------- 内部状态 ----------------
        self._lock = threading.RLock()
        self._latest = None          # 最新一帧目标（dict）
        self._seq = 0                # 收到帧的序号
        self._published_seq = -1     # 已发布的序号
        self._last_gripper = 0.0
        self._last_moveit_cmd = None
        self._last_moveit_time = 0.0
        self._phone_live_until = 0.0
        self._keyboard_live_until = 0.0
        self._servo_target_active = False
        self._cmd_change_time = 0.0   # 目标最近一次发生明显变化的时间
        self._tf_warn_time = 0.0
        self._stopping = False
        self._kb_replay_confirm_until = 0.

        self._ws_clients = set()
        self._ws_clients_lock = threading.Lock()
        self._loop = None
        self._ws_stop = None
        self._ws_thread = None

        # ---------------- 键盘模式状态 ----------------
        self._kb_axes = 'XYZ'
        self._kb_pos = list(self.kb_start)
        self._kb_axis = 0
        self._kb_step = self.kb_step
        self._kb_steps = (0.005, 0.01, 0.02, 0.05, 0.10)
        self._kb_initial_quat = [0.0, 0.0, 0.0, 1.0]
        self._kb_fd = None
        self._kb_saved_tty = None
        self._kb_thread = None

        # J0 独立关节模式。没有新鲜关节反馈/模式服务确认时绝不发送角度。
        self._j0_paused = False
        self._phone_resume_required = False
        self._j0_active = False
        self._j0_pending = None
        self._j0_angle = None
        self._j0_stamp = 0.0
        self._j0_target = None
        self._j0_step = 1.0  # degrees
        self._j0_pub = self.create_publisher(Float64, '/j0/target_angle', 1)
        self._j0_client = self.create_client(SetBool, '/teleop/j0_mode')
        self._joint_sub = self.create_subscription(
            JointState, '/joint_states', self._on_joint_state, 10)
        self._j0_mode_sub = self.create_subscription(
            Bool, '/teleop/j0_active', self._on_j0_mode,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        # ---------------- Web 页面状态 ----------------
        self._web_ref = None
        self._imu = ImuCalibration()
        self._phone_paused = False
        self._imu_phone_origin = None
        self._imu_robot_origin = None
        self._imu_resume_session = None
        self._phone_epoch = 0
        self._init_imu_profiles(str(self.declare_parameter(
            'imu_calibration_file', '~/.config/diode_arm_teleop_app/imu_calibrations.json').value))
        self._web_httpd = None
        self._web_thread = None
        self._automation_active = False
        self._automation_needs_sync = False
        self._motion_web = MotionWebBridge(self)
        self._last_motion_phase = None
        if self.teleop_mode == 'keyboard':
            self._motion_status_sub = self.create_subscription(
                String, '/semi_auto/status', self._on_motion_status, 10)
        self._automation_sub = self.create_subscription(
            Bool, '/teleop/automation_active', self._on_automation_mode,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        # 初始化会 spin_once 等待 TF。此时不能运行发布定时器，否则可能在
        # TF 尚未就绪时把默认单位四元数当作目标发送，导致启动即旋转。
        if self.teleop_mode == 'keyboard':
            self._init_keyboard_state()
            # 当前位姿只是键盘起点，不是运动指令。第一次输入变化后才下发。
            self._last_moveit_cmd = dict(self._latest)
            self._servo_target_active = False
            self._phone_live_until = 0.0
            self._published_seq = self._seq
            self._start_keyboard()
            self.get_logger().info(
                'Keyboard mode: 1/2/3 = X/Y/Z, 4 = J0 angle, ←/→ = -/+, '
                's = step, p = status, r = sync current pose, Ctrl-C = quit')
        self.create_timer(1.0 / self.publish_rate, self._publish_latest)
        self.create_timer(1.0 / self.robot_state_rate, self._broadcast_robot_state)
        self._start_ws_server()
        if self.web_ui:
            self._start_web_server()
        self.get_logger().info(f'Default control: {self.arm_label} {self.arm}, TF {self.robot_state_link}, target {self.moveit_topic}')
        self.get_logger().info('ARPose has been ready, waiting for phone connection...')
        self.get_logger().info(
            f'WebSocket: ws://<本机局域网IP>:{self.port} '
            f'(mode: {self.teleop_mode}, pose frame: {self.frame_id}, '
            f'topic: {pose_topic})')

    # ---------------- WebSocket 服务端 ----------------
    def _start_ws_server(self):
        self._loop = asyncio.new_event_loop()
        self._ws_thread = threading.Thread(
            target=self._run_ws_loop, name='arpose_ws', daemon=True)
        self._ws_thread.start()

    def _run_ws_loop(self):
        asyncio.set_event_loop(self._loop)
        self._ws_stop = asyncio.Event()
        try:
            self._loop.run_until_complete(self._ws_service())
        except Exception as exc:  # noqa: BLE001 - 线程退出前只打印
            if rclpy.ok() and not self._stopping:
                self.get_logger().error(f'WebSocket server stopped: {exc!r}')

    async def _ws_service(self):
        async with ws_serve(self._on_connect, self.host, self.port,
                            ping_interval=20, ping_timeout=20,
                            max_size=1 << 20):
            self.get_logger().info(
                f'WebSocket server listening on {self.host}:{self.port}')
            await self._ws_stop.wait()  # shutdown 时优雅关闭服务端

    async def _on_connect(self, websocket, *args):
        # websockets >=10 只会传 websocket；旧版本还会传 path
        peer = getattr(websocket, 'remote_address', 'unknown')
        self.get_logger().info(f'ARPose connected: {peer}')
        with self._ws_clients_lock:
            self._ws_clients.add(websocket)
        try:
            async for message in websocket:
                self._handle_ws_message(message)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'ARPose connection error: {exc!r}')
        finally:
            with self._ws_clients_lock:
                self._ws_clients.discard(websocket)
            self.get_logger().info('ARPose disconnected')

    # ---------------- 消息解析 ----------------
    def _handle_ws_message(self, message):
        try:
            data = json.loads(message)
            pos = data['position']
            x = float(pos['x'])
            y = float(pos['y'])
            z = float(pos['z'])
            if 'qx' in pos:
                qx = float(pos['qx'])
                qy = float(pos['qy'])
                qz = float(pos['qz'])
                qw = float(pos['qw'])
            else:
                # 兼容别的实现：orientation 单独一个对象
                ori = data.get('orientation') or {}
                qx = float(ori['x'])
                qy = float(ori['y'])
                qz = float(ori['z'])
                qw = float(ori['w'])
            gripper = float(data.get('gripper', 0.0))
        except (ValueError, KeyError, TypeError) as exc:
            self.get_logger().warn(
                f'Ignoring malformed ARPose message: {exc!r}',
                throttle_duration_sec=2.0)
            return

        if not all(math.isfinite(v) for v in (x, y, z, qx, qy, qz, qw, gripper)):
            self.get_logger().warn(
                'Ignoring non-finite ARPose message', throttle_duration_sec=2.0)
            return

        norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
        if norm < 1e-9:
            self.get_logger().warn(
                'Ignoring ARPose message with zero quaternion',
                throttle_duration_sec=2.0)
            return
        qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
        gripper = max(0.0, min(1.0, gripper))

        with self._lock:
            if self._j0_paused or self._phone_resume_required or self._phone_paused or getattr(self, '_automation_active', False):
                return
            self._phone_live_until = max(self._phone_live_until, time.monotonic() + 0.3)
            prev = self._latest
            if self.teleop_mode == 'keyboard':
                # 手机的位置字段忽略，只用姿态；位置来自键盘
                if prev is None:
                    cmd = dict(x=self._kb_pos[0], y=self._kb_pos[1],
                               z=self._kb_pos[2],
                               qx=qx, qy=qy, qz=qz, qw=qw,
                               gripper=gripper)
                    self._cmd_change_time = time.monotonic()
                else:
                    cmd = dict(prev, qx=qx, qy=qy, qz=qz, qw=qw,
                               gripper=gripper)
                    if self._orientation_changed(prev, cmd):
                        self._cmd_change_time = time.monotonic()
                self._latest = cmd
                self._seq += 1
            else:
                self._latest = dict(x=x, y=y, z=z,
                                    qx=qx, qy=qy, qz=qz, qw=qw,
                                    gripper=gripper)
                self._seq += 1
                if prev is None or self._cmd_changed(prev, self._latest):
                    self._cmd_change_time = time.monotonic()

    def _orientation_changed(self, a, b):
        dot = abs(a['qx'] * b['qx'] + a['qy'] * b['qy'] +
                  a['qz'] * b['qz'] + a['qw'] * b['qw'])
        angle = 2.0 * math.acos(min(1.0, dot))
        return angle >= self.moveit_min_rotation

    def _cmd_changed(self, a, b):
        dx = b['x'] - a['x']
        dy = b['y'] - a['y']
        dz = b['z'] - a['z']
        dist = math.sqrt(dx * dx + dy * dy + dz * dz)
        dot = abs(b['qx'] * a['qx'] + b['qy'] * a['qy'] +
                  b['qz'] * a['qz'] + b['qw'] * a['qw'])
        angle = 2.0 * math.acos(min(1.0, dot))
        return (dist + 1e-9 >= self.moveit_min_translation or
                angle >= self.moveit_min_rotation)

    # ---------------- 发布 ----------------
    def _publish_latest(self):
        # Compose and publish under one lock: a phone pause cannot race with
        # a staged phone frame or cancel an active keyboard translation.
        with self._lock:
            cmd = self._latest
            if cmd is None or not self._arm_input_live(time.monotonic()):
                self._servo_target_active = False
                return
            new_frame = self._seq != self._published_seq
            self._published_seq = self._seq
            self._last_gripper = cmd['gripper']
            moveit_due = (self.moveit_pub is not None and self._moveit_target_due(cmd))
            if new_frame:
                stamp = self.get_clock().now().to_msg()
                pose_stamped = PoseStamped()
                pose_stamped.header.stamp = stamp
                pose_stamped.header.frame_id = self.frame_id
                pose_stamped.pose = self._make_pose(cmd)
                self.pose_pub.publish(pose_stamped)
                self.gripper_pub.publish(Float32(data=cmd['gripper']))
            if moveit_due:
                self.moveit_pub.publish(self._make_pose(cmd))
        if moveit_due:
            self.get_logger().info(
                f'MoveIt target sent: ({cmd["x"]:.3f}, '
                f'{cmd["y"]:.3f}, {cmd["z"]:.3f}), '
                f'quat=({cmd["qx"]:.3f}, {cmd["qy"]:.3f}, '
                f'{cmd["qz"]:.3f}, {cmd["qw"]:.3f})')

    def _arm_input_live(self, now):
        if self._imu.collecting or self._j0_paused or getattr(self, '_automation_active', False):
            return False
        return (now < self._keyboard_live_until or
                (not self._phone_paused and not self._phone_resume_required and
                 now < self._phone_live_until))

    def _moveit_target_due(self, cmd):
        now = time.monotonic()
        # Independent input lifetimes: a paused/disconnected phone neither
        # shortens a keyboard command nor keeps its own old target alive.
        if not self._arm_input_live(now):
            self._servo_target_active = False
            return False
        # 默认连续跟随，不等手机停稳；可通过参数恢复停稳等待。
        # 下发限频，执行器 QoS(1) 只保留最新待处理目标。
        if now - self._cmd_change_time < self.moveit_settle_time:
            return False
        if now - self._last_moveit_time < 1.0 / self.moveit_rate:
            return False
        last = self._last_moveit_cmd
        if last is not None and not self._cmd_changed(last, cmd) and not self._servo_target_active:
            return False
        if self.moveit_pub.get_subscription_count() == 0:
            self.get_logger().warn(
                'MoveIt target has no subscriber: start demo.launch.py and '
                'wait for hello_moveit; target not sent',
                throttle_duration_sec=5.0)
            return False
        self._servo_target_active = True
        self._last_moveit_cmd = cmd
        self._last_moveit_time = now
        return True

    @staticmethod
    def _make_pose(cmd):
        pose = Pose()
        pose.position.x = cmd['x']
        pose.position.y = cmd['y']
        pose.position.z = cmd['z']
        pose.orientation.x = cmd['qx']
        pose.orientation.y = cmd['qy']
        pose.orientation.z = cmd['qz']
        pose.orientation.w = cmd['qw']
        return pose

    # ---------------- 键盘模式 ----------------
    def _init_keyboard_state(self):
        """位置起点优先取当前末端实际位姿（TF），取不到用参数。"""
        deadline = time.monotonic() + 3.0
        while rclpy.ok() and not self._stopping and time.monotonic() < deadline:
            try:
                tf = self.tf_buffer.lookup_transform(
                    self.frame_id, self.robot_state_link, rclpy.time.Time())
            except Exception:  # noqa: BLE001 - TF 还没起来
                rclpy.spin_once(self, timeout_sec=0.1)
                continue
            t = tf.transform.translation
            q = tf.transform.rotation
            self._kb_pos = [t.x, t.y, t.z]
            self._kb_initial_quat = [q.x, q.y, q.z, q.w]
            with self._lock:
                if self._latest is None:
                    self._latest = dict(
                        x=t.x, y=t.y, z=t.z,
                        qx=q.x, qy=q.y, qz=q.z, qw=q.w,
                        gripper=self._last_gripper)
                else:
                    self._latest = dict(
                        self._latest, x=t.x, y=t.y, z=t.z)
                self._seq += 1
            self.get_logger().info(
                'keyboard start from current EE pose: '
                f'({t.x:.3f}, {t.y:.3f}, {t.z:.3f})')
            return

        self.get_logger().warn(
            'keyboard: TF not available, using keyboard_start_* = '
            f'({self.kb_start[0]:.3f}, {self.kb_start[1]:.3f}, '
            f'{self.kb_start[2]:.3f})')
        with self._lock:
            if self._latest is None:
                q = self._kb_initial_quat
                self._latest = dict(
                    x=self._kb_pos[0], y=self._kb_pos[1], z=self._kb_pos[2],
                    qx=q[0], qy=q[1], qz=q[2], qw=q[3],
                    gripper=self._last_gripper)
                self._seq += 1

    def _start_keyboard(self):
        try:
            fd = os.open('/dev/tty', os.O_RDWR)
        except OSError as exc:
            self.get_logger().error(
                f'keyboard mode needs a terminal (/dev/tty): {exc}')
            return
        try:
            saved = termios.tcgetattr(fd)
            tty.setcbreak(fd)   # cbreak 保留 Ctrl-C
        except Exception as exc:  # noqa: BLE001
            os.close(fd)
            self.get_logger().error(f'keyboard: cannot set terminal mode: {exc}')
            return
        self._kb_fd = fd
        self._kb_saved_tty = saved
        self._kb_thread = threading.Thread(
            target=self._keyboard_loop, args=(fd,),
            name='arpose_keyboard', daemon=True)
        self._kb_thread.start()

    def _keyboard_loop(self, fd):
        while rclpy.ok() and not self._stopping:
            event = self._read_key_event(fd, 0.2)
            if event is None:
                continue
            kind, value = event
            if kind == 'arrow':
                self._kb_replay_confirm_until = 0.
                sign = 1.0 if value in ('right', 'up') else -1.0
                if self._j0_paused:
                    self._kb_move_j0(sign * self._j0_step)
                else:
                    self._kb_move(sign * self._kb_step)
            elif kind == 'key':
                if self._kb_motion_key(value):
                    continue
                if value in ('1', '2', '3'):
                    self._kb_select_arm(int(value) - 1)
                elif value == '4':
                    self._kb_request_mode(True)
                elif value == '0' and self._j0_paused:
                    self._kb_set_j0(0.0)
                elif value in ('s', 'S') and self._j0_paused:
                    steps = (1.0, 2.0, 5.0)
                    self._j0_step = steps[(steps.index(self._j0_step) + 1) % len(steps)]
                    self.get_logger().info(f'[J0] step -> {self._j0_step:.0f} deg')
                elif value in ('s', 'S'):
                    if self._kb_step in self._kb_steps:
                        i = self._kb_steps.index(self._kb_step)
                        self._kb_step = self._kb_steps[
                            (i + 1) % len(self._kb_steps)]
                    else:
                        self._kb_step = self._kb_steps[0]
                    self.get_logger().info(
                        f'[keyboard] step -> {self._kb_step * 1000:.0f} mm')
                elif value in ('p', 'P'):
                    self._kb_print_status()
                elif value in ('r', 'R'):
                    self._kb_sync_current_pose()
                elif value in ('h', 'H', '?'):
                    self._kb_print_help()

    def _kb_motion_key(self, key):
        """Use the existing guarded ROS services, without waiting in the input loop."""
        if key == '7':
            self._kb_replay_confirm_until = time.monotonic() + 3.
            self.get_logger().warn(
                '[动作] 回放会运动：3 秒内按 Enter 确认一次回放；其他键取消。8 随时请求停止。')
            return True
        confirm = self._kb_replay_confirm_until
        self._kb_replay_confirm_until = 0.
        if key in ('\r', '\n'):
            if time.monotonic() >= confirm:
                return True
            action = 'replay'
        else:
            action = {'5': 'record_start', '6': 'record_stop', '8': 'stop'}.get(key)
        if action is None:
            return False
        threading.Thread(target=self._kb_motion_command, args=(action,),
                         name='keyboard_motion', daemon=True).start()
        return True

    def _kb_motion_command(self, action):
        try:
            result = self._motion_web.command(dict(action=action))
            self.get_logger().info(f'[动作] {result["message"]}')
        except Exception as exc:  # service errors must not kill the input thread
            self.get_logger().error(f'[动作] {exc}')

    @staticmethod
    def _read_key_event(fd, timeout):
        """返回 ('key', ch) / ('arrow', 'left'|'right'|'up'|'down') / None。"""
        if not select.select([fd], [], [], timeout)[0]:
            return None
        first = os.read(fd, 1)
        if not first:
            return None
        if first != b'\x1b':
            return ('key', first.decode('utf-8', 'replace'))

        # 方向键是 ESC 开头的转义序列：\x1b[A/B/C/D，有些终端是 \x1bOA..OD
        seq = b''
        while len(seq) < 8:
            if not select.select([fd], [], [], 0.02)[0]:
                break
            ch = os.read(fd, 1)
            if not ch:
                break
            seq += ch
            if ch.isalpha() or ch == b'~':
                break
        arrows = {
            b'[A': 'up', b'[B': 'down', b'[C': 'right', b'[D': 'left',
            b'OA': 'up', b'OB': 'down', b'OC': 'right', b'OD': 'left',
        }
        if seq in arrows:
            return ('arrow', arrows[seq])
        return ('other', seq)

    def _kb_move(self, delta):
        with self._lock:
            if self._imu.collecting:
                self.get_logger().warn('方向标定进行中，键盘位置输入暂不可用；完成或退出标定后自动恢复')
                return
            if getattr(self, '_automation_active', False):
                return
            if getattr(self, '_automation_needs_sync', False):
                if not self._kb_sync_current_pose():
                    return
                self._automation_needs_sync = False
                self._pause_phone()
            axis = self._kb_axis
            new = list(self._kb_pos)
            new[axis] = min(max(new[axis] + delta,
                                self.kb_min[axis]), self.kb_max[axis])
            clamped = abs(new[axis] - self._kb_pos[axis]) < 1e-9
            if not clamped:
                self._kb_pos = new
                if self._latest is None:
                    q = self._kb_initial_quat
                    self._latest = dict(
                        x=new[0], y=new[1], z=new[2],
                        qx=q[0], qy=q[1], qz=q[2], qw=q[3],
                        gripper=self._last_gripper)
                else:
                    self._latest = dict(
                        self._latest, x=new[0], y=new[1], z=new[2])
                self._seq += 1
                self._cmd_change_time = time.monotonic()
                self._keyboard_live_until = time.monotonic() + 1.0
            pos = list(self._kb_pos)
        if clamped:
            self.get_logger().info(
                f'[keyboard] {self._kb_axes[axis]} at limit '
                f'[{self.kb_min[axis]:.3f}, {self.kb_max[axis]:.3f}]')
        else:
            self.get_logger().info(
                f'[keyboard] {self._kb_axes[axis]} {delta:+.3f} -> '
                f'({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f})')

    def _kb_sync_current_pose(self):
        """丢弃未达到的目标，把键盘位置和姿态重新对准实际末端。"""
        try:
            tf = self.tf_buffer.lookup_transform(
                self.frame_id, self.robot_state_link, rclpy.time.Time())
            age = (self.get_clock().now() -
                   rclpy.time.Time.from_msg(tf.header.stamp)).nanoseconds / 1e9
            if age > 2.0:
                raise RuntimeError(f'TF is stale ({age:.1f}s)')
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'Cannot sync current pose: {exc}')
            return False
        t, q = tf.transform.translation, tf.transform.rotation
        with self._lock:
            self._kb_pos = [t.x, t.y, t.z]
            self._kb_initial_quat = [q.x, q.y, q.z, q.w]
            self._latest = dict(
                x=t.x, y=t.y, z=t.z, qx=q.x, qy=q.y, qz=q.z, qw=q.w,
                gripper=self._last_gripper)
            self._last_moveit_cmd = dict(self._latest)
            self._servo_target_active = False
            self._phone_live_until = self._keyboard_live_until = 0.0
            self._cmd_change_time = time.monotonic()
            self._web_ref = None
            self._imu_phone_origin = None
            self._imu_robot_origin = None
            self._imu_resume_session = None
            if self._imu.mapping is not None:
                self._phone_paused = True
            # Internal sync while paused must not release old phone input.
            if not self._j0_paused:
                self._phone_resume_required = False
            self._seq += 1
        self.get_logger().info(
            '[keyboard] synced to actual EE pose; '
            'keep phone still and press "重新对准" before rotating it')
        self._kb_print_status()
        return True

    def _on_joint_state(self, msg):
        try:
            angle = float(msg.position[msg.name.index('J0')])
        except (ValueError, IndexError):
            return
        if math.isfinite(angle):
            with self._lock:
                self._j0_angle = angle
                self._j0_stamp = time.monotonic()

    def _on_automation_mode(self, msg):
        with self._lock:
            if msg.data == self._automation_active:
                return
            self._automation_active = msg.data
            self._automation_needs_sync = True
            self._pause_phone()
            self._keyboard_live_until = 0.
            self._servo_target_active = False

    def _on_motion_status(self, msg):
        """Show record/replay phase changes in the keyboard terminal."""
        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if not isinstance(data, dict) or data.get('arm') != getattr(self, 'arm', None):
            return
        phase = data.get('phase')
        if phase in (None, '') or phase == self._last_motion_phase:
            return
        self._last_motion_phase = phase
        detail = str(data.get('detail', ''))
        hints = {
            'recording': '录制中：按 6 保存，8 丢弃。',
            'recorded': detail,
            'record_failed': detail + ' 旧文件保留，可直接按 5 重新录制。',
            'acquiring': '回放准备中，键盘暂锁定；按 8 可请求停止。',
            'planning': '回放规划接入路径中，键盘暂锁定；按 8 可请求停止。',
            'validating': '回放碰撞检查中，键盘暂锁定；按 8 可请求停止。',
            'approach': '回放接入路径执行中，键盘暂锁定；按 8 可请求停止。',
            'playback': '回放执行中，键盘暂锁定；按 8 可请求停止。',
            'done': detail,
            'preview_ok': detail,
            'stopped': detail,
            'failed': detail,
            'locked_fault': detail,
        }
        if phase in hints:
            self.get_logger().info(f'[动作] 阶段 {phase}: {hints[phase]}')

    def _on_j0_mode(self, msg):
        with self._lock:
            self._j0_active = msg.data
            if msg.data:
                self._j0_paused = True
                self._phone_resume_required = True
                self._phone_live_until = self._keyboard_live_until = 0.0
                self._servo_target_active = False
                if self._j0_target is None:
                    self._j0_target = self._j0_angle
            # False alone must not resume a stale arm target. Keys 1/2/3
            # explicitly synchronize current TF before unpausing publication.

    def _kb_select_arm(self, axis):
        if getattr(self, '_automation_active', False):
            return
        self._kb_axis = axis
        if self._j0_paused:
            self._kb_request_mode(False)
        else:
            self.get_logger().info(f'[keyboard] axis -> {self._kb_axes[axis]}')

    def _kb_request_mode(self, active):
        with self._lock:
            if getattr(self, '_automation_active', False):
                return
            if self._imu.collecting:
                self.get_logger().warn('方向标定进行中，请先完成或退出标定，再切换底座电机模式')
                return
            if self._j0_pending is not None:
                self.get_logger().warn('[J0] mode switch pending; wait')
                return
            # J0 remains an arm-wide interlock, independent of phone pause.
            self._j0_paused = True
            self._phone_resume_required = True
            self._phone_live_until = self._keyboard_live_until = 0.0
            self._servo_target_active = False
            if not self._j0_client.service_is_ready():
                self.get_logger().warn('[J0] mode service unavailable; arm input paused. '
                                       'Start/restart demo, then retry 4 or 1/2/3')
                return
            if active and (self._j0_angle is None or
                           time.monotonic() - self._j0_stamp > 1.0):
                self.get_logger().warn('[J0] no fresh joint state; cannot enter angle mode')
                return
            request = SetBool.Request()
            request.data = active
            future = self._j0_client.call_async(request)
            self._j0_pending = future
        future.add_done_callback(lambda result: self._kb_mode_done(result, active))

    def _kb_mode_done(self, future, active):
        with self._lock:
            self._j0_pending = None
        try:
            response = future.result()
            if not response.success:
                self.get_logger().warn(f'[J0] {response.message}; retry the mode key')
                return
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'[J0] mode switch failed: {exc}; input stays paused')
            return
        with self._lock:
            self._j0_active = active
            self._j0_target = self._j0_angle
        if active:
            self.get_logger().info('[J0] angle mode: arrows +/- degrees, s step, '
                                   '0 return zero (within 10 deg), p actual/target, '
                                   '1/2/3 return to arm; phone arm input PAUSED')
            self._kb_print_status()
        elif self._kb_sync_current_pose():
            with self._lock:
                self._j0_paused = False
            self.get_logger().info('[J0] arm mode resumed from actual pose; phone PAUSED until web re-align; '
                                   'ARPose: re-align/clutch, then press r')

    def _kb_move_j0(self, degrees):
        with self._lock:
            if self._imu.collecting:
                return
            target = self._j0_target
        if target is None:
            self.get_logger().warn('[J0] press 4 and wait for angle mode confirmation')
            return
        self._kb_set_j0(target + math.radians(degrees))

    def _kb_set_j0(self, target):
        with self._lock:
            if getattr(self, '_automation_active', False):
                return
            if self._imu.collecting:
                return
            if not self._j0_active or self._j0_pending is not None:
                self.get_logger().warn('[J0] angle mode not confirmed; press 4 and wait')
                return
            if self._j0_angle is None or time.monotonic() - self._j0_stamp > 1.0:
                self.get_logger().warn('[J0] joint state stale; target not sent')
                return
            if not math.isfinite(target) or abs(target) > math.radians(30) + 1e-9:
                self.get_logger().warn('[J0] target outside +/-30 deg; target not sent')
                return
            if abs(target - self._j0_angle) > math.radians(10) + 1e-9:
                self.get_logger().warn('[J0] target over 10 deg ahead; wait, or press 4 '
                                       'to reset target to actual angle')
                return
            if not self._j0_pub.get_subscription_count():
                self.get_logger().warn('[J0] no executor subscriber; target not sent')
                return
            self._j0_target = target
            self._j0_pub.publish(Float64(data=target))
        self.get_logger().info(f'[J0] requested angle {math.degrees(target):+.1f} deg '
                               '(not a motion-success confirmation)')

    def _kb_print_status(self):
        if self._j0_paused:
            with self._lock:
                actual, target = self._j0_angle, self._j0_target
                fresh = time.monotonic() - self._j0_stamp < 1.0
            actual_text = 'unknown' if actual is None else f'{math.degrees(actual):+.2f}'
            target_text = 'unknown' if target is None else f'{math.degrees(target):+.2f}'
            self.get_logger().info(f'[J0] actual={actual_text} deg, target={target_text} deg, '
                                   f'step={self._j0_step:.0f} deg, fresh={fresh}, '
                                   f'active={self._j0_active}; arm input PAUSED')
            return
        with self._lock:
            cmd = self._latest
            pos = list(self._kb_pos)
        quat = (0.0, 0.0, 0.0, 1.0) if cmd is None else (
            cmd['qx'], cmd['qy'], cmd['qz'], cmd['qw'])
        self.get_logger().info(
            f'[keyboard] axis={self._kb_axes[self._kb_axis]} '
            f'step={self._kb_step * 1000:.0f}mm '
            f'pos=({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f}) '
            f'quat=({quat[0]:.3f}, {quat[1]:.3f}, {quat[2]:.3f}, {quat[3]:.3f})')

    def _kb_print_help(self):
        self.get_logger().info(
            '[keyboard] 1/2/3 选 X/Y/Z, 4 选底部 J0 角度, ←/→ 减小/增大, '
            '↑/↓ 也可加减, s 切步长, 0 J0回零, p 状态, r 对准实际末端；'
            '5 开始录制, 6 停止保存, 7 后按 Enter 回放一次, 8 停止/丢弃录制, Ctrl-C 退出')

    # ---------------- Web 页面（手机浏览器） ----------------
    @staticmethod
    def _detect_lan_ip():
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                sock.connect(('8.8.8.8', 80))
                return sock.getsockname()[0]
            finally:
                sock.close()
        except OSError:
            return '127.0.0.1'

    def _start_web_server(self):
        try:
            cert = os.path.join(self.web_cert_dir, 'cert.pem')
            key = os.path.join(self.web_cert_dir, 'key.pem')
            ip = self._detect_lan_ip()
            if self.web_cert_regen or not (
                    os.path.exists(cert) and os.path.exists(key)):
                os.makedirs(self.web_cert_dir, exist_ok=True)
                san = f'subjectAltName=IP:{ip},IP:127.0.0.1,DNS:localhost'
                subprocess.run(
                    ['openssl', 'req', '-x509', '-newkey', 'rsa:2048',
                     '-nodes', '-days', '3650', '-keyout', key, '-out', cert,
                     '-subj', '/CN=ar-teleop', '-addext', san],
                    check=True, capture_output=True)
                self.get_logger().info(
                    f'web: generated self-signed cert for {ip}')

            context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
            context.load_cert_chain(cert, key)
            _WebHandler.node = self
            httpd = _WebServer(('0.0.0.0', self.web_port), _WebHandler)
            httpd.socket = context.wrap_socket(httpd.socket, server_side=True)
            self._web_httpd = httpd
            self._web_thread = threading.Thread(
                target=httpd.serve_forever, name='arpose_web', daemon=True)
            self._web_thread.start()
            self.get_logger().info(
                f'Web IMU page: https://{ip}:{self.web_port}/  '
                '(self-signed cert, accept the warning once)')
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'web UI disabled: {exc!r}')

    def _fresh_imu_transform(self):
        tf = self.tf_buffer.lookup_transform(self.frame_id, self.robot_state_link, rclpy.time.Time())
        age = (self.get_clock().now() - rclpy.time.Time.from_msg(tf.header.stamp)).nanoseconds / 1e9
        if not -0.05 <= age <= 0.5:
            raise ValueError('机器人位置反馈中断了。请先检查机器人程序和连接，恢复后再试；手机控制保持暂停。')
        return tf.transform

    def _init_imu_profiles(self, path):
        self._imu_profiles = CalibrationProfiles(path)
        profile = self._imu_profiles.default()
        if self._imu_profiles.error:
            self.get_logger().warn('已保存的手机标定未加载：'+self._imu_profiles.error)
        elif profile is not None:
            self._imu.load_profile(profile)
            self._pause_phone()  # Loading a file never starts motion or blocks the keyboard.

    def _imu_status(self):
        with self._lock:
            return dict(self._imu.status(), paused=self._phone_paused, arm=self.arm,
                        saved_profiles=self._imu_profiles.status(), phone_epoch=self._phone_epoch,
                        keyboard_blocked=self._imu.collecting or self._j0_paused or getattr(self, '_automation_active', False),
                        keyboard_block_reason=('automation' if getattr(self, '_automation_active', False) else 'calibration' if self._imu.collecting else
                                               'j0' if self._j0_paused else None),
                        arm_label=self.arm_label, robot_state_link=self.robot_state_link,
                        moveit_target_topic=self.moveit_topic, frame_id=self.frame_id)

    def _pause_phone(self):
        """Stop phone input only; preserve any active keyboard translation."""
        self._phone_epoch += 1
        self._phone_paused = True
        self._phone_live_until = 0.0
        if time.monotonic() >= self._keyboard_live_until:
            self._servo_target_active = False
        self._imu_phone_origin = self._imu_robot_origin = None
        self._imu_resume_session = None
        self._phone_resume_required = True

    def _handle_imu_calibration(self, data):
        if not isinstance(data, dict):
            raise ValueError('请求必须是 JSON 对象')
        action, session = data.get('action'), data.get('session')
        with self._lock:
            if getattr(self, '_automation_active', False) and action != 'pause':
                raise ValueError('动作回放占用控制权，请等待完成或停止。')
            if action == 'start':
                if self._j0_paused or self._j0_pending is not None:
                    raise ValueError('电脑目前在底座电机模式。请在遥控终端按 1、2 或 3 切回手臂控制，等机械臂停稳，再开始方向设置。')
                if 'second_axis' in data:
                    raise ValueError('方向设置步骤已更新，请刷新手机页面后重新开始。')
                self._imu.start(session, data.get('hand', 'right' if self.arm == 'arm1' else 'left'))
                self._pause_phone()
                # Only calibration, not ordinary phone pause, blocks keyboard.
                self._keyboard_live_until = 0.0
                self._servo_target_active = False
            elif action == 'capture':
                if data.get('phase') != self._imu.phase:
                    raise ValueError('这一步已经记录过了。请看页面上的新步骤，不要重复记录。')
                self._imu.capture(session, data.get('samples'), data.get('sample_age_ms'))
            elif action == 'apply':
                save = data.get('save', False)
                if not isinstance(save, bool):
                    raise ValueError('请选择“保存并使用”或“仅本次使用”。')
                record = None
                if save:
                    # Persist before committing: disk failure keeps the review
                    # available so the person can retry or use it temporarily.
                    candidate = self._imu.candidate_profile(session)
                    record = self._imu_profiles.save(**candidate, name=data.get('name', ''))
                self._imu.apply(session)
                if record is not None:
                    self._imu.profile_id, self._imu.profile_name = record['id'], record['name']
                self._pause_phone()
            elif action == 'use_profile':
                if self._imu.collecting:
                    raise ValueError('请先完成或退出当前方向设置，再切换已保存的方案。')
                record = self._imu_profiles.select(data.get('profile_id'))
                self._pause_phone()
                self._imu.load_profile(record)
            elif action == 'cancel':
                self._imu.cancel(session)
                self._pause_phone()
            elif action == 'clear':
                if self._imu.collecting:
                    self._imu.check_session(session)
                self._imu = ImuCalibration()
                self._pause_phone()
            elif action == 'pause':
                self._pause_phone()
            elif action == 'resume':
                # A failed re-alignment must never leave the previous stream live.
                self._pause_phone()
                if self._imu.collecting or self._j0_paused or self._j0_pending is not None:
                    raise ValueError('还不能开始遥控：请先完成或退出方向设置；如果电脑在底座电机模式，请按 1、2 或 3 切回手臂控制。')
                reference_required = (self._imu.profile_id is not None and
                                      (self._imu.needs_reference or session != self._imu.active_session))
                if reference_required and data.get('reference_pose') is not True:
                    raise ValueError('使用已保存的方案时，请先把拿手机的手臂在身体侧面抬平，保持原来的握法，再点“侧面已抬平，开始手机控制”。不需要重做两个标定动作。')
                if (self._imu.mapping is not None and session != self._imu.active_session and
                        self._imu.profile_id is None):
                    raise ValueError('这次标定没有保存，不能跨手机页面沿用。请重新标定，或选择一套已保存的方案。')
                age = data.get('sample_age_ms')
                if not isinstance(age, (int, float)) or not math.isfinite(age) or not 0 <= age <= 250:
                    raise ValueError('手机方向数据中断了。请保持本页打开，检查运动传感器权限，拿稳手机后再试。')
                origin = quaternion(data.get('qabs'))
                try:
                    tf = self._fresh_imu_transform()
                except Exception as exc:
                    raise ValueError('暂时读不到机器人当前的位置和朝向，手机控制保持暂停。请检查机器人程序和连接，恢复后再点“开始手机控制”。') from exc
                q = tf.rotation
                if reference_required:
                    self._imu.bind_reference(session, origin)
                self._imu_phone_origin = origin
                self._imu_robot_origin = quaternion([q.x, q.y, q.z, q.w])
                self._imu_resume_session = session
                if self._latest is None:
                    self._kb_pos = [tf.translation.x, tf.translation.y, tf.translation.z]
                    self._latest = dict(x=tf.translation.x, y=tf.translation.y, z=tf.translation.z,
                                        gripper=self._last_gripper)
                # Re-align orientation only; preserve keyboard position and
                # any pending keyboard publication.
                self._latest = dict(self._latest, qx=q.x, qy=q.y, qz=q.z, qw=q.w)
                self._phone_live_until = 0.0
                self._web_ref = list(self._imu_robot_origin)
                self._phone_resume_required, self._phone_paused = False, False
                self._seq += 1
                if time.monotonic() >= self._keyboard_live_until:
                    self._last_moveit_cmd = dict(self._latest)
                    self._servo_target_active = False
                    self._published_seq = self._seq
            else:
                raise ValueError('没有认出这次操作，请刷新手机页面后重试。')
            return self._imu_status()

    def _handle_web_pose(self, raw):
        data = json.loads(raw.decode('utf-8'))
        if not isinstance(data, dict):
            raise ValueError('姿态必须是 JSON 对象')
        with self._lock:
            if self._phone_paused:
                return  # Late/in-flight packets cannot drive the arm during calibration.
            if self._imu.profile_id is not None and data.get('phone_epoch') != self._phone_epoch:
                return  # Never interpret a late packet with a newly selected profile.
            if data.get('reset'):
                self._web_ref = None
                self._imu_phone_origin = self._imu_robot_origin = None
                self._imu_resume_session = None
                self._phone_live_until = 0.0
                if time.monotonic() >= self._keyboard_live_until:
                    self._servo_target_active = False
                if self._imu.mapping is not None:
                    self._pause_phone()  # Calibrated control requires absolute IMU re-alignment.
                elif not self._j0_paused:
                    self._phone_resume_required = False
                return
            if self._j0_paused or self._phone_resume_required:
                return
            if self._imu.mapping is not None:
                if (data.get('session') != self._imu.active_session or
                        self._imu_phone_origin is None or self._imu_robot_origin is None):
                    raise ValueError('请回到完成方向设置的手机页面，拿稳手机，再点“开始手机控制”。')
                qabs = quaternion(data.get('qabs'))
                delta = multiply(qabs, inverse(self._imu_phone_origin))
                mapped = multiply(multiply(self._imu.mapping, delta), inverse(self._imu.mapping))
                # Base-frame yaw must PRE-multiply the starting end-effector attitude.
                target = quaternion(multiply(mapped, self._imu_robot_origin))
            else:
                if self._imu_resume_session is not None and data.get('session') != self._imu_resume_session:
                    raise ValueError('另一个手机页面正在控制。请先暂停遥控，再在当前手机页面拿稳手机，点“开始手机控制”。')
                dq = quaternion(data.get('qrel'))
                if self._web_ref is None:
                    try:
                        tf = self.tf_buffer.lookup_transform(self.frame_id, self.robot_state_link, rclpy.time.Time())
                        q = tf.transform.rotation
                        self._web_ref = quaternion([q.x, q.y, q.z, q.w])
                    except Exception as exc:
                        raise ValueError('读不到机器人当前的位置和朝向。请先启动机器人程序，等位置反馈恢复后再试。') from exc
                mapped = multiply(multiply(self.web_map, dq), inverse(self.web_map))
                target = quaternion(multiply(self._web_ref, mapped))
            self._phone_live_until = max(self._phone_live_until, time.monotonic()+0.3)
            prev = self._latest
            if prev is None:
                cmd = dict(x=self._kb_pos[0], y=self._kb_pos[1], z=self._kb_pos[2],
                           qx=target[0], qy=target[1], qz=target[2], qw=target[3],
                           gripper=self._last_gripper)
                self._cmd_change_time = time.monotonic()
            else:
                cmd = dict(prev, qx=target[0], qy=target[1], qz=target[2], qw=target[3])
                if self._orientation_changed(prev, cmd):
                    self._cmd_change_time = time.monotonic()
            self._latest = cmd
            self._seq += 1

    # ---------------- 回传 robot_state ----------------
    def _broadcast_robot_state(self):
        with self._ws_clients_lock:
            clients = list(self._ws_clients)
        if not clients or self._loop is None:
            return

        try:
            tf = self.tf_buffer.lookup_transform(
                self.frame_id, self.robot_state_link, rclpy.time.Time())
        except Exception as exc:  # noqa: BLE001
            now = time.monotonic()
            if now - self._tf_warn_time > 5.0:
                self._tf_warn_time = now
                self.get_logger().warn(
                    f'Cannot read TF {self.frame_id} -> '
                    f'{self.robot_state_link}: {exc}')
            return

        t = tf.transform.translation
        q = tf.transform.rotation
        with self._lock:
            gripper = self._last_gripper

        payload = {
            'type': 'robot_state',
            'timestamp': int(time.time() * 1000.0),
            'gripper': gripper,
            'position': {'x': t.x, 'y': t.y, 'z': t.z},
            'orientation': {'x': q.x, 'y': q.y, 'z': q.z, 'w': q.w},
        }
        text = json.dumps(payload, separators=(',', ':'))
        for websocket in clients:
            try:
                future = asyncio.run_coroutine_threadsafe(
                    websocket.send(text), self._loop)
                # 取走异常，避免断线后日志刷 "Future exception was never retrieved"
                future.add_done_callback(lambda fut: fut.exception())
            except Exception:  # noqa: BLE001 - 单个连接失败不影响其它
                pass

    # ---------------- 退出 ----------------
    def shutdown(self):
        self._stopping = True
        if self._kb_thread is not None:
            self._kb_thread.join(timeout=1.0)
            self._kb_thread = None
        if self._kb_fd is not None:
            try:
                termios.tcsetattr(
                    self._kb_fd, termios.TCSADRAIN, self._kb_saved_tty)
            except Exception:  # noqa: BLE001
                pass
            try:
                os.close(self._kb_fd)
            except Exception:  # noqa: BLE001
                pass
            self._kb_fd = None
        if self._web_httpd is not None:
            try:
                self._web_httpd.shutdown()
                self._web_httpd.server_close()
            except Exception:  # noqa: BLE001
                pass
            self._web_httpd = None
        if self._web_thread is not None:
            self._web_thread.join(timeout=2.0)
            self._web_thread = None
        if self._loop is not None and self._ws_stop is not None:
            self._loop.call_soon_threadsafe(self._ws_stop.set)
        if self._ws_thread is not None:
            self._ws_thread.join(timeout=3.0)
        self._ws_thread = None


def main(args=None):
    rclpy.init(args=args)
    node = ArTeleopNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
