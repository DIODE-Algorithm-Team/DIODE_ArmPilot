"""DIODE serial protocol v1 reference codec (no ROS or third-party dependency)."""
from dataclasses import dataclass
import math
import struct
import zlib

JOINT_NAMES = ('J0',) + tuple(f'A{a}_J{j}' for a in (1, 2) for j in range(1, 8)) + (
    'A1_gripper_joint', 'A2_gripper_joint')
HEADER = struct.Struct('<2sBBIIH')
HELLO, ENABLE, STOP, COMMAND, HELLO_ACK, STATE = 1, 2, 3, 0x10, 0x81, 0x90
READY, ENABLED, ESTOP, VELOCITY_VALID = 1, 2, 4, 8


@dataclass(frozen=True)
class Frame:
    kind: int
    session: int
    sequence: int
    payload: bytes = b''

    def encode(self):
        if len(self.payload) > 256 or not 0 < self.session <= 0xffffffff:
            raise ValueError('invalid payload/session')
        header = HEADER.pack(b'\xa5\x5a', 1, self.kind, self.session, self.sequence, len(self.payload))
        data = header + self.payload
        return data + struct.pack('<I', zlib.crc32(data))


class Parser:
    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        self.buffer.extend(data)
        frames = []
        while len(self.buffer) >= HEADER.size + 4:
            magic, version, kind, session, sequence, size = HEADER.unpack_from(self.buffer)
            if magic != b'\xa5\x5a' or version != 1 or size > 256:
                del self.buffer[0]
                continue
            total = HEADER.size + size + 4
            if len(self.buffer) < total:
                break
            body = self.buffer[:total-4]
            if zlib.crc32(body) != struct.unpack_from('<I', self.buffer, total-4)[0]:
                del self.buffer[0]
                continue
            frames.append(Frame(kind, session, sequence, bytes(self.buffer[HEADER.size:total-4])))
            del self.buffer[:total]
        return frames


def newer(sequence, previous):
    return 0 < ((sequence - previous) & 0xffffffff) < 0x80000000


def state_payload(positions, velocities=None, uptime_ms=0, accepted=0, flags=READY, fault=0):
    if velocities is not None:
        flags |= VELOCITY_VALID
    else:
        velocities = [0.] * 17
    return struct.pack('<IIHH', uptime_ms & 0xffffffff, accepted, flags, fault) + _joints(positions, velocities)


def command_payload(positions, velocities=None):
    return struct.pack('<HH', 100, int(velocities is not None)) + _joints(positions, velocities or [0.] * 17)


def _joints(positions, velocities):
    if len(positions) != 17 or len(velocities) != 17:
        raise ValueError('all 17 joints required')
    values = [float(v) for pair in zip(positions, velocities) for v in pair]
    if not all(math.isfinite(v) for v in values):
        raise ValueError('nonfinite joint data')
    for i, (p, v) in enumerate(zip(positions, velocities)):
        lo, hi, speed = (-math.pi, math.pi, 1.) if i < 15 else (0., .02, .02)
        if not lo <= p <= hi or abs(v) > speed:
            raise ValueError('joint data outside model bounds')
    return struct.pack('<34f', *values)
