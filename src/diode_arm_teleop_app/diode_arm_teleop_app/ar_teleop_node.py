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

可选：把目标位姿再发布一份 geometry_msgs/Pose 到 /arm0/targetpose，
用于配合 robot_moveit_core 里的 hello_moveit 节点（它收 Pose 后 plan+execute）。
因为 plan+execute 比手机 30Hz 慢，这一路默认限速 5Hz 并有位移/姿态死区，不等待手机停稳。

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
from std_msgs.msg import Bool, Float32, Float64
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


# ---------------- 手机网页（不装 App，只用 deviceorientation） ----------------
_WEB_PAGE = r"""<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1, user-scalable=no">
<title>Arm IMU</title>
<style>
  html,body{height:100%;margin:0}
  body{font-family:system-ui,-apple-system,"Noto Sans CJK SC",sans-serif;background:#111;color:#eee;
       display:flex;flex-direction:column;align-items:center;justify-content:center;gap:18px;padding:24px;box-sizing:border-box}
  h1{margin:0;font-size:22px;font-weight:600}
  button{font-size:20px;padding:14px 30px;border:0;border-radius:12px;background:#2f6fed;color:#fff}
  button:disabled{opacity:.35}
  #reset{background:#3a3a3a}
  #status{font-size:15px;color:#9fe6a0;text-align:center;min-height:1.4em}
  #hint{font-size:13px;color:#888;text-align:center;line-height:1.6;max-width:520px}
</style>
</head>
<body>
  <h1>机械臂姿态遥控</h1>
  <button id="start">开始</button>
  <button id="reset" disabled>重新对准</button>
  <div id="status">未开始</div>
  <div id="hint">
    手机姿态控制末端姿态，位置在电脑键盘上用 1/2/3 + ←/→ 调节。<br>
    保持本页面在前台、屏幕常亮；手机请竖直握持。
  </div>
<script>
const startBtn = document.getElementById('start');
const resetBtn = document.getElementById('reset');
const statusEl = document.getElementById('status');

let running = false;
let q0 = null;
let lastQ = null;
let sending = false;
let lastSent = 0;
let wakeLock = null;

function qmul(a, b) {
  const [ax, ay, az, aw] = a;
  const [bx, by, bz, bw] = b;
  return [
    aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx,
    aw * bz + ax * by - ay * bx + az * bw,
    aw * bw - ax * bx - ay * by - az * bz,
  ];
}
function qinv(q) { return [-q[0], -q[1], -q[2], q[3]]; }
function qnorm(q) {
  const n = Math.hypot(q[0], q[1], q[2], q[3]);
  if (n < 1e-9) return [0, 0, 0, 1];
  return [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
}
// W3C: R = Rz(alpha) * Rx(beta) * Ry(gamma)
function deviceQuat(alpha, beta, gamma) {
  const d = Math.PI / 180;
  const a = (alpha || 0) * d, b = (beta || 0) * d, g = (gamma || 0) * d;
  const qz = [0, 0, Math.sin(a / 2), Math.cos(a / 2)];
  const qx = [Math.sin(b / 2), 0, 0, Math.cos(b / 2)];
  const qy = [0, Math.sin(g / 2), 0, Math.cos(g / 2)];
  return qnorm(qmul(qmul(qz, qx), qy));
}
function sendJson(obj) {
  if (sending) return;
  sending = true;
  const ctl = new AbortController();
  const timer = setTimeout(() => ctl.abort(), 800);
  fetch('/pose', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(obj),
    signal: ctl.signal,
  }).catch(() => {}).finally(() => { clearTimeout(timer); sending = false; });
}
function onOrientation(ev) {
  if (ev.alpha === null && ev.beta === null && ev.gamma === null) return;
  lastQ = deviceQuat(ev.alpha, ev.beta, ev.gamma);
  if (!running || !q0) return;
  const now = performance.now();
  if (now - lastSent < 30) return;
  lastSent = now;
  const qrel = qmul(qinv(q0), lastQ);
  sendJson({ qrel: { x: qrel[0], y: qrel[1], z: qrel[2], w: qrel[3] } });
}
function setStatus(s) { statusEl.textContent = s; }
async function start() {
  if (running) return;
  try {
    if (typeof DeviceOrientationEvent === 'undefined') {
      setStatus('浏览器不支持 deviceorientation（需要 HTTPS）');
      return;
    }
    if (typeof DeviceOrientationEvent.requestPermission === 'function') {
      const p = await DeviceOrientationEvent.requestPermission();
      if (p !== 'granted') { setStatus('没有获得运动传感器权限'); return; }
    }
  } catch (e) {
    setStatus('权限请求失败：' + e);
    return;
  }
  window.addEventListener('deviceorientation', onOrientation, true);
  setStatus('等待传感器数据…');
  setTimeout(() => {
    if (!lastQ) { setStatus('没有收到姿态数据：确认 HTTPS + 传感器权限'); return; }
    q0 = lastQ;
    running = true;
    startBtn.disabled = true;
    resetBtn.disabled = false;
    setStatus('已开始，姿态发送中');
    sendJson({ reset: true });
    if (navigator.wakeLock) {
      navigator.wakeLock.request('screen').then(l => { wakeLock = l; }).catch(() => {});
    }
  }, 1200);
}
startBtn.addEventListener('click', start);
resetBtn.addEventListener('click', () => {
  if (!running || !lastQ) return;
  q0 = lastQ;
  sendJson({ reset: true });
  setStatus('已重新对准');
});
document.addEventListener('visibilitychange', () => {
  if (document.visibilityState === 'visible' && wakeLock === null && navigator.wakeLock) {
    navigator.wakeLock.request('screen').then(l => { wakeLock = l; }).catch(() => {});
  }
});
</script>
</body>
</html>
"""


class _WebHandler(http.server.BaseHTTPRequestHandler):
    """只服务一个页面 + 一个 POST /pose。"""
    node = None
    protocol_version = 'HTTP/1.1'   # 复用连接，避免 30Hz 下反复 TLS 握手

    def do_GET(self):
        if self.path in ('/', '/index.html'):
            body = _WEB_PAGE.encode('utf-8')
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)
        elif self.path == '/favicon.ico':
            self.send_response(204)
            self.end_headers()
        else:
            self.send_response(404)
            self.end_headers()

    def do_POST(self):
        if self.path != '/pose':
            self.send_response(404)
            self.end_headers()
            return
        try:
            length = int(self.headers.get('Content-Length', '0'))
            raw = self.rfile.read(length) if length > 0 else b''
            if self.node is not None:
                self.node._handle_web_pose(raw)
            self.send_response(204)
            self.end_headers()
        except Exception:  # noqa: BLE001
            self.send_response(400)
            self.end_headers()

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
        moveit_topic = self.declare_parameter(
            'moveit_target_topic', '/arm0/targetpose').value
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
            'robot_state_link', 'A1_J7').value

        # ---------------- 操作模式 ----------------
        # ar: 手机位姿直接作为目标；keyboard: 手机只给姿态，位置由键盘调
        mode = str(self.declare_parameter('teleop_mode', 'ar').value).lower()
        if mode not in ('ar', 'keyboard'):
            self.get_logger().warn(
                f"Unknown teleop_mode '{mode}', falling back to 'ar'")
            mode = 'ar'
        self.teleop_mode = mode

        # 键盘模式：初始位置、步长、活动范围（base_link，单位 m）
        self.kb_start = [
            float(self.declare_parameter('keyboard_start_x', -0.40).value),
            float(self.declare_parameter('keyboard_start_y', 0.0).value),
            float(self.declare_parameter('keyboard_start_z', 1.20).value),
        ]
        self.kb_min = [
            float(self.declare_parameter('keyboard_min_x', -0.65).value),
            float(self.declare_parameter('keyboard_min_y', -0.35).value),
            float(self.declare_parameter('keyboard_min_z', 1.05).value),
        ]
        self.kb_max = [
            float(self.declare_parameter('keyboard_max_x', 0.00).value),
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
        self._lock = threading.Lock()
        self._latest = None          # 最新一帧目标（dict）
        self._seq = 0                # 收到帧的序号
        self._published_seq = -1     # 已发布的序号
        self._last_gripper = 0.0
        self._last_moveit_cmd = None
        self._last_moveit_time = 0.0
        self._target_live_until = 0.0
        self._servo_target_active = False
        self._cmd_change_time = 0.0   # 目标最近一次发生明显变化的时间
        self._tf_warn_time = 0.0
        self._stopping = False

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
        self._web_httpd = None
        self._web_thread = None

        # 初始化会 spin_once 等待 TF。此时不能运行发布定时器，否则可能在
        # TF 尚未就绪时把默认单位四元数当作目标发送，导致启动即旋转。
        if self.teleop_mode == 'keyboard':
            self._init_keyboard_state()
            # 当前位姿只是键盘起点，不是运动指令。第一次输入变化后才下发。
            self._last_moveit_cmd = dict(self._latest)
            self._servo_target_active = False
            self._target_live_until = 0.0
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
            if self._j0_paused or self._phone_resume_required:
                return
            self._target_live_until = max(self._target_live_until, time.monotonic() + 0.3)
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
        with self._lock:
            cmd = self._latest
            if cmd is None or self._j0_paused:
                return
            new_frame = self._seq != self._published_seq
            self._published_seq = self._seq
            self._last_gripper = cmd['gripper']
            # 即使没有新帧，也要重试尚在等待停稳/限速的 MoveIt 目标。
            moveit_due = (self.moveit_pub is not None and
                          self._moveit_target_due(cmd))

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
            self.get_logger().info(
                f'MoveIt target sent: ({cmd["x"]:.3f}, '
                f'{cmd["y"]:.3f}, {cmd["z"]:.3f}), '
                f'quat=({cmd["qx"]:.3f}, {cmd["qy"]:.3f}, '
                f'{cmd["qz"]:.3f}, {cmd["qw"]:.3f})')

    def _moveit_target_due(self, cmd):
        now = time.monotonic()
        # Heartbeats exist only while real input is live; never replay a disconnected phone.
        if now > self._target_live_until:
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
                sign = 1.0 if value in ('right', 'up') else -1.0
                if self._j0_paused:
                    self._kb_move_j0(sign * self._j0_step)
                else:
                    self._kb_move(sign * self._kb_step)
            elif kind == 'key':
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
                self._target_live_until = time.monotonic() + 1.0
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
            self._target_live_until = 0.0
            self._cmd_change_time = time.monotonic()
            self._web_ref = None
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

    def _on_j0_mode(self, msg):
        with self._lock:
            self._j0_active = msg.data
            if msg.data:
                self._j0_paused = True
                self._phone_resume_required = True
                if self._j0_target is None:
                    self._j0_target = self._j0_angle
            # False alone must not resume a stale arm target. Keys 1/2/3
            # explicitly synchronize current TF before unpausing publication.

    def _kb_select_arm(self, axis):
        self._kb_axis = axis
        if self._j0_paused:
            self._kb_request_mode(False)
        else:
            self.get_logger().info(f'[keyboard] axis -> {self._kb_axes[axis]}')

    def _kb_request_mode(self, active):
        with self._lock:
            if self._j0_pending is not None:
                self.get_logger().warn('[J0] mode switch pending; wait')
                return
            # Pause immediately, including while a switch is refused as busy.
            self._j0_paused = True
            self._phone_resume_required = True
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
            target = self._j0_target
        if target is None:
            self.get_logger().warn('[J0] press 4 and wait for angle mode confirmation')
            return
        self._kb_set_j0(target + math.radians(degrees))

    def _kb_set_j0(self, target):
        with self._lock:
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
            '↑/↓ 也可加减, s 切步长, 0 J0回零, p 状态, r 对准实际末端, Ctrl-C 退出')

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

    def _handle_web_pose(self, raw):
        try:
            data = json.loads(raw.decode('utf-8'))
        except Exception:  # noqa: BLE001
            return
        if data.get('reset'):
            with self._lock:
                self._web_ref = None
                if not self._j0_paused:
                    self._phone_resume_required = False
            self.get_logger().info('web: orientation reference reset')
            return
        q = data.get('qrel')
        if not isinstance(q, dict):
            return
        try:
            dq = [float(q['x']), float(q['y']),
                  float(q['z']), float(q['w'])]
        except (KeyError, TypeError, ValueError):
            return
        if not all(math.isfinite(v) for v in dq):
            return
        dq = _quat_norm(dq)

        with self._lock:
            if self._j0_paused or self._phone_resume_required:
                return
            if self._web_ref is None:
                try:
                    tf = self.tf_buffer.lookup_transform(
                        self.frame_id, self.robot_state_link,
                        rclpy.time.Time())
                    ref = [tf.transform.rotation.x, tf.transform.rotation.y,
                           tf.transform.rotation.z, tf.transform.rotation.w]
                except Exception:  # noqa: BLE001
                    ref = [0.0, 0.0, 0.0, 1.0]
                    self.get_logger().warn(
                        'web: no TF yet, reference = identity; '
                        'press "重新对准" after the robot is up')
                self._web_ref = _quat_norm(ref)
                self.get_logger().info(
                    'web: latched reference orientation '
                    f'({self._web_ref[0]:.3f}, {self._web_ref[1]:.3f}, '
                    f'{self._web_ref[2]:.3f}, {self._web_ref[3]:.3f})')

            # target = R_ref * M * dq * M^-1
            mapped = _quat_mul(
                _quat_mul(self.web_map, dq), _quat_inv(self.web_map))
            target = _quat_mul(self._web_ref, mapped)

            self._target_live_until = max(self._target_live_until, time.monotonic() + 0.3)
            prev = self._latest
            if prev is None:
                cmd = dict(
                    x=self._kb_pos[0], y=self._kb_pos[1], z=self._kb_pos[2],
                    qx=target[0], qy=target[1], qz=target[2], qw=target[3],
                    gripper=self._last_gripper)
                self._cmd_change_time = time.monotonic()
            else:
                cmd = dict(prev, qx=target[0], qy=target[1],
                           qz=target[2], qw=target[3])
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
