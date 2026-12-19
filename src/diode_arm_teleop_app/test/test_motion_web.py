from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock
import json
import threading
import time
import pytest
from diode_arm_teleop_app.motion_web import MotionWebBridge


def bridge():
    node = Mock(); node.arm = 'arm1'; node._lock = threading.RLock()
    node._imu = SimpleNamespace(collecting=False); node._j0_paused = False
    def client(*args):
        value = Mock(); value.wait_for_service.return_value = True
        f = Future(); f.set_result(SimpleNamespace(success=True, message='accepted, not completed'))
        value.call_async.return_value = f
        return value
    node.create_client.side_effect = client
    b = MotionWebBridge(node)
    b.on_status(SimpleNamespace(data=json.dumps(dict(arm='arm1',phase='idle',busy=False,ready=True,feedback_ready=True))))
    return b


def test_matching_fresh_status_required_but_stop_always_reaches_service():
    b = bridge(); b.received = time.monotonic()-2
    with pytest.raises(ValueError, match='超时'): b.command(dict(action='replay'))
    assert b.command(dict(action='stop'))['accepted']
    b.received = time.monotonic(); b.state['arm'] = 'arm0'
    with pytest.raises(ValueError, match='不一致'): b.command(dict(action='record_start'))
    assert b.command(dict(action='stop'))['accepted']


def test_stop_is_not_queued_behind_other_http_command():
    b = bridge(); b.command_lock.acquire()
    try:
        with pytest.raises(ValueError, match='尚未应答'): b.command(dict(action='record_stop'))
        assert b.command(dict(action='stop'))['accepted']
    finally: b.command_lock.release()


def test_replay_pauses_phone_and_keyboard_before_service():
    b = bridge(); result = b.command(dict(action='replay'))
    assert result['accepted'] and result['message']=='accepted, not completed'
    b.node._pause_phone.assert_called_once()
    assert b.node._keyboard_live_until==0. and not b.node._servo_target_active
    b.node._imu.collecting=True
    with pytest.raises(ValueError, match='方向标定'): b.command(dict(action='record_start'))


def test_rejection_and_unknown_action_never_report_success():
    b = bridge()
    with pytest.raises(ValueError, match='未知'): b.command(dict(action='run'))
    f = Future(); f.set_result(SimpleNamespace(success=False,message='busy'))
    b.clients['record_start'].call_async.return_value=f
    with pytest.raises(ValueError, match='busy'): b.command(dict(action='record_start'))
    b.command_lock.acquire(); b.command_lock.release()
