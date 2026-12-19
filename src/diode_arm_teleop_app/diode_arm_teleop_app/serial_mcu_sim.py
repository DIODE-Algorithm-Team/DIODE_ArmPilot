"""Reference MCU state machine and PTY simulator. NEVER opens a real serial port."""
import argparse
import errno
import json
import math
import os
import pty
import select
import struct
import time
import tty

from .serial_protocol import (Frame, Parser, HELLO, HELLO_ACK, ENABLE, STOP, COMMAND,
                              STATE, READY, ENABLED, state_payload, command_payload, newer)


class VirtualMCU:
    def __init__(self):
        self.session = self.rx_seq = self.tx_seq = self.accepted = 0
        self.enabled = False
        self.positions = [0.]*17
        self.velocities = [0.]*17
        self.fault = 0
        self.deadline = self.last_command = 0.

    def frame(self, kind, payload=b''):
        self.tx_seq = (self.tx_seq+1) & 0xffffffff
        return Frame(kind, self.session, self.tx_seq, payload)

    def tick(self, now):
        if self.enabled and now >= self.deadline:
            self.enabled = False
            self.velocities = [0.]*17
            self.fault = 1  # watchdog: controlled hold/brakes, not gravity release

    def handle(self, frame, now):
        self.tick(now)
        if frame.kind == HELLO:
            if self.enabled or not frame.session or frame.payload:
                return []
            self.session, self.rx_seq, self.tx_seq = frame.session, frame.sequence, 0
            self.accepted = self.fault = 0
            return [self.frame(HELLO_ACK, struct.pack('<BH', 17, 100))]
        if not self.session or frame.session != self.session or not newer(frame.sequence, self.rx_seq):
            return []
        if frame.kind == STOP and not frame.payload:
            self.enabled = False
            self.velocities = [0.]*17
            self.rx_seq = frame.sequence
        elif frame.kind == ENABLE and not frame.payload and not self.fault:
            self.enabled = True
            self.deadline, self.last_command = now+.1, now
            self.rx_seq = frame.sequence
        elif frame.kind == COMMAND and self.enabled:
            if len(frame.payload) != 140:
                return []
            lease, flags = struct.unpack_from('<HH', frame.payload)
            values = struct.unpack_from('<34f', frame.payload, 4)
            q, v = list(values[::2]), list(values[1::2])
            try:
                if lease != 100 or flags not in (0, 1):
                    return []
                command_payload(q, v)  # Model bounds and finite checks, independently of host.
                dt = now-self.last_command
                if not 0 < dt <= .1:
                    return []
                for i in range(17):
                    speed = 1. if i < 15 else .02
                    if abs(q[i]-self.positions[i]) > speed*dt+1e-4:
                        return []
            except (ValueError, OverflowError):
                return []
            self.velocities = [(b-a)/dt for a, b in zip(self.positions, q)]
            self.positions = q
            self.rx_seq = self.accepted = frame.sequence
            self.last_command, self.deadline = now, now+.1
        return []

    def feedback(self, now):
        self.tick(now)
        flags = READY | (ENABLED if self.enabled else 0)
        # Simulated measured velocity is optional in exactly the same way as MCU feedback.
        payload = state_payload(self.positions, [0.]*17, int(now*1000), self.accepted, flags, self.fault)
        return self.frame(STATE, payload)


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=0., help='seconds; zero runs until Ctrl-C')
    opts = parser.parse_args(args)
    master, slave = pty.openpty()
    tty.setraw(slave)
    os.set_blocking(master, False)
    print(json.dumps(dict(port=os.ttyname(slave), mock=True)), flush=True)
    mcu, decoder, pending = VirtualMCU(), Parser(), bytearray()
    start = next_state = time.monotonic()
    try:
        while not opts.duration or time.monotonic()-start < opts.duration:
            now = time.monotonic()
            readable, writable, _ = select.select([master], [master] if pending else [], [], .002)
            if readable:
                try:
                    data = os.read(master, 4096)
                except OSError as exc:
                    if exc.errno not in (errno.EIO, errno.EAGAIN):
                        raise
                    data = b''
                for frame in decoder.feed(data):
                    for response in mcu.handle(frame, now):
                        pending.extend(response.encode())
            if mcu.session and now >= next_state:
                pending.extend(mcu.feedback(now).encode())
                next_state = now+.01
            if pending:
                try:
                    count = os.write(master, pending)
                    del pending[:count]
                except BlockingIOError:
                    pass
            if len(pending) > 65536:
                raise RuntimeError('simulated serial receiver stopped reading')
    except KeyboardInterrupt:
        pass
    finally:
        os.close(master); os.close(slave)


if __name__ == '__main__':
    main()
