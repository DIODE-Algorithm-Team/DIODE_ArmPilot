"""Keyboard recording controls use guarded services, not direct robot commands."""
from unittest.mock import Mock, patch

import pytest
from diode_arm_teleop_app.ar_teleop_node import ArTeleopNode


def node():
    n = object.__new__(ArTeleopNode)
    n._kb_replay_confirm_until = 0.
    n.get_logger = Mock()
    n._motion_web = Mock()
    return n


@pytest.mark.parametrize('key, action', [('5', 'record_start'), ('6', 'record_stop'), ('8', 'stop')])
def test_keyboard_dispatch_is_async_and_uses_existing_services(key, action):
    n = node()
    with patch('diode_arm_teleop_app.ar_teleop_node.threading.Thread') as thread:
        assert n._kb_motion_key(key)
        assert thread.call_args.kwargs['args'] == (action,)
        assert thread.call_args.kwargs['target'] == n._kb_motion_command
        thread.return_value.start.assert_called_once()
    n._motion_web.command.assert_not_called()


def test_replay_requires_explicit_enter_within_three_seconds():
    n = node()
    with patch('diode_arm_teleop_app.ar_teleop_node.time.monotonic', return_value=10.), \
            patch('diode_arm_teleop_app.ar_teleop_node.threading.Thread') as thread:
        n._kb_motion_key('7')
        thread.assert_not_called()
        n._kb_motion_key('\r')
        assert thread.call_args.kwargs['args'] == ('replay',)
        thread.reset_mock()
        n._kb_motion_key('\r')  # confirmation consumed
        thread.assert_not_called()


@pytest.mark.parametrize('cancel', ['timeout', 'other_key', 'stop'])
def test_expired_or_cancelled_confirmation_never_replays(cancel):
    n = node()
    with patch('diode_arm_teleop_app.ar_teleop_node.time.monotonic', return_value=10.):
        n._kb_motion_key('7')
    with patch('diode_arm_teleop_app.ar_teleop_node.time.monotonic', return_value=14. if cancel == 'timeout' else 11.), \
            patch('diode_arm_teleop_app.ar_teleop_node.threading.Thread') as thread:
        if cancel == 'other_key': n._kb_motion_key('1')
        if cancel == 'stop': n._kb_motion_key('8')
        thread.reset_mock()
        n._kb_motion_key('\n')
        thread.assert_not_called()


def test_backend_rejection_is_logged_not_reported_as_success():
    n = node(); n._motion_web.command.side_effect = ValueError('not enabled')
    n._kb_motion_command('replay')
    n.get_logger().error.assert_called_once()
    n.get_logger().info.assert_not_called()
