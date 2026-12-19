import struct
import pytest
from diode_arm_teleop_app.serial_protocol import (
    Frame, Parser, JOINT_NAMES, HELLO, HELLO_ACK, ENABLE, STOP, COMMAND,
    command_payload, newer, state_payload)
from diode_arm_teleop_app.serial_mcu_sim import VirtualMCU


def test_frame_fragmentation_noise_crc_and_concatenation():
    frame = Frame(COMMAND, 123, 42, b'1234')
    encoded = frame.encode()
    corrupt = bytearray(encoded); corrupt[-1] ^= 1
    parser = Parser()
    assert not parser.feed(b'noise'+corrupt+encoded[:7])
    assert parser.feed(encoded[7:]+encoded) == [frame, frame]
    assert len(parser.buffer) == 0
    assert JOINT_NAMES[8] == 'A2_J1' and len(JOINT_NAMES) == 17
    assert newer(0, 0xffffffff) and not newer(1, 1) and not newer(1, 2)


def test_payload_sizes_and_optional_velocities():
    assert len(command_payload([0.]*17)) == 140
    assert len(state_payload([0.]*17)) == 148
    assert struct.unpack_from('<HH', command_payload([0.]*17)) == (100, 0)
    assert struct.unpack_from('<HH', command_payload([0.]*17, [0.]*17)) == (100, 1)


@pytest.mark.parametrize('values', [[0.]*16, [float('nan')]*17, [4.]*17, [0.]*16+[.03]])
def test_bad_joint_commands_rejected(values):
    with pytest.raises(ValueError):
        command_payload(values)


def test_mcu_no_boot_motion_and_watchdog():
    mcu = VirtualMCU()
    q = [0.]*17
    assert not mcu.enabled
    ack = mcu.handle(Frame(HELLO, 123, 1), 10.)
    assert len(ack) == 1 and ack[0].kind == HELLO_ACK
    assert not mcu.enabled
    mcu.handle(Frame(COMMAND, 123, 2, command_payload(q)), 10.01)
    assert mcu.accepted == 0
    mcu.handle(Frame(ENABLE, 123, 3), 10.02)
    q[8] = .005
    mcu.handle(Frame(COMMAND, 123, 4, command_payload(q)), 10.03)
    assert mcu.accepted == 4 and mcu.enabled
    deadline = mcu.deadline
    mcu.handle(Frame(COMMAND, 123, 4, command_payload(q)), 10.08)
    mcu.handle(Frame(COMMAND, 999, 5, command_payload(q)), 10.09)
    assert mcu.deadline == deadline
    mcu.tick(10.14)
    assert not mcu.enabled and mcu.fault == 1
    mcu.handle(Frame(ENABLE, 123, 6), 10.15)
    assert not mcu.enabled


def test_bad_command_is_atomic_and_cannot_refresh_watchdog():
    mcu = VirtualMCU()
    mcu.handle(Frame(HELLO, 123, 1), 1.)
    mcu.handle(Frame(ENABLE, 123, 2), 1.01)
    initial = list(mcu.positions)
    payload = bytearray(command_payload([0.]*17))
    struct.pack_into('<f', payload, 4, float('nan'))
    mcu.handle(Frame(COMMAND, 123, 3, bytes(payload)), 1.02)
    q = [0.]*17; q[8] = .5
    mcu.handle(Frame(COMMAND, 123, 4, command_payload(q)), 1.03)
    assert mcu.positions == initial and mcu.accepted == 0
    mcu.handle(Frame(STOP, 123, 5), 1.04)
    assert not mcu.enabled
