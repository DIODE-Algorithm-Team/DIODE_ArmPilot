"""Bounded HTTP-to-ROS recording controls. HTTP threads never command joints."""
import json
import threading
import time

from std_msgs.msg import String
from std_srvs.srv import Trigger


class MotionWebBridge:
    ACTIONS = ('record_start', 'record_stop', 'replay', 'stop')

    def __init__(self, node):
        self.node = node
        self.lock = threading.RLock()
        self.command_lock = threading.Lock()
        self.received = 0.
        self.state = {}
        self.clients = {a: node.create_client(Trigger, '/semi_auto/'+a) for a in self.ACTIONS}
        self.subscription = node.create_subscription(String, '/semi_auto/status', self.on_status, 10)

    def on_status(self, msg):
        try:
            value = json.loads(msg.data)
            if not isinstance(value, dict) or value.get('arm') not in ('arm0', 'arm1'):
                return
        except (ValueError, TypeError):
            return
        with self.lock:
            self.state, self.received = value, time.monotonic()

    def status(self):
        with self.lock:
            value = dict(self.state)
            value['online'] = time.monotonic()-self.received < 1.
        value['matching_arm'] = value.get('arm') == self.node.arm
        if value['online'] and value['matching_arm'] and not value.get('feedback_ready', False):
            value['detail'] = '等待新鲜的 17 关节反馈；录制和回放暂不可用。'
        if value['online'] and value['matching_arm'] and value.get('feedback_ready', False) and not value.get('ready', False):
            value['detail'] = 'MoveIt 规划/碰撞/执行服务尚未就绪，回放按钮暂不可用。'
        if not value['online']:
            value['detail'] = '录制节点未连接或状态超时；请启动录制程序。'
        elif not value['matching_arm']:
            value['detail'] = '录制节点控制臂与当前手机不一致，操作已禁用。'
        return value

    def command(self, data):
        if not isinstance(data, dict) or data.get('action') not in self.ACTIONS:
            raise ValueError('未知录制操作。')
        action = data['action']
        # Stop bypasses the command lock and stale status: never queue it behind save.
        locked = action != 'stop'
        if locked and not self.command_lock.acquire(blocking=False):
            raise ValueError('上一项操作尚未应答，请查看状态；不要重复发送。')
        try:
            state = self.status()
            if action != 'stop':
                if not state['online'] or not state['matching_arm'] or (action in ('record_start', 'replay') and not state.get('feedback_ready', False)) or (action == 'replay' and not state.get('ready', False)):
                    raise ValueError(state['detail'])
                if action in ('record_start', 'replay'):
                    with self.node._lock:
                        if self.node._imu.collecting or self.node._j0_paused:
                            raise ValueError('请先退出方向标定或底座电机模式。')
                        if action == 'replay':
                            self.node._pause_phone()
                            self.node._keyboard_live_until = 0.
                            self.node._servo_target_active = False
            client = self.clients[action]
            if not client.wait_for_service(timeout_sec=.3):
                raise ValueError('录制服务未就绪，请检查录制节点终端。')
            future = client.call_async(Trigger.Request())
            event = threading.Event()
            future.add_done_callback(lambda _: event.set())
            if not event.wait(6.):
                # A request might already have taken effect; never resend automatically.
                raise ValueError('服务应答超时，操作可能已生效；请看实时状态，必要时点停止，勿重复点击。')
            response = future.result()
            if not response.success:
                raise ValueError(response.message)
            return dict(accepted=True, message=response.message, status=self.status())
        finally:
            if locked:
                self.command_lock.release()
