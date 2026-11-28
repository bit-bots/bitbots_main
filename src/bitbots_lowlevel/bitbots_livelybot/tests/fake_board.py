"""Emulated livelybot CAN board for tests of robot_node without hardware.

Creates one pseudo terminal per CAN port, prints their device paths as JSON (in serial_id order) and answers like the
board: firmware version (SET_NUM), motor versions, feature version, motor states (motors follow the commanded
positions immediately). All received frames are logged as JSON lines to the file given as second argument.

    python fake_board.py <motor ids per port, e.g. 6,6,4,4,2> <log file> [major.minor.patch motor firmware]
"""

import json
import os
import random
import select
import struct
import sys
import tty


def crc8(data: bytes, crc: int = 0xFF) -> int:
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8C if crc & 1 else crc >> 1
    return crc


def crc16(data: bytes, crc: int = 0xFFFF) -> int:
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    return crc


def frame(cmd: int, payload: bytes) -> bytes:
    head = bytes([cmd]) + struct.pack("<H", len(payload))
    return bytes([0xF7]) + head + bytes([crc8(head)]) + struct.pack("<H", crc16(payload)) + payload


class Port:
    def __init__(self, serial_id: int, motor_count: int, version: tuple[int, int, int], log):
        self.master, slave = os.openpty()
        tty.setraw(self.master)
        self.device = os.ttyname(slave)
        self.serial_id = serial_id
        self.ids = list(range(1, motor_count + 1))
        self.version = version
        self.positions = {i: 0 for i in self.ids}  # raw units
        self.buf = b""
        self.fun_v = 1
        self.log = log

    def handle(self, cmd: int, payload: bytes):
        entry = {"port": self.serial_id, "cmd": cmd, "len": len(payload)}
        reply = None
        if cmd == 0x05:  # SET_NUM: board firmware 4.2
            reply = frame(0x05, bytes([0, 0, 4, 2]))
        elif cmd == 0x0B:  # motor versions
            reply = frame(0x0B, b"".join(bytes([i, *self.version]) for i in self.ids))
        elif cmd == 0x0C:  # feature version
            self.fun_v = payload[0]
            reply = frame(0x0C, bytes([self.fun_v]))
        elif cmd in (0x06, 0x0A):  # motor states
            # Encoder noise of one raw unit (identical feedback would look like a dead connection to the HCM)
            pos = {i: self.positions[i] + random.randint(-1, 1) for i in self.ids}
            if cmd == 0x06:
                reply = frame(0x06, b"".join(struct.pack("<Bhhh", i, pos[i], 0, 0) for i in self.ids))
            else:
                reply = frame(0x0A, b"".join(struct.pack("<BBBhhh", i, 0, 0, pos[i], 0, 0) for i in self.ids))
        elif cmd == 0xB0:  # pos/vel/torque/kp/kd per id
            entries = [struct.unpack_from("<hhhhh", payload, o) for o in range(0, len(payload), 10)]
            entry["entries"] = entries
            for i, (pos, _vel, _tqe, _kp, _kd) in enumerate(entries, start=1):
                if pos != -32768 and i in self.positions:
                    self.positions[i] = pos
        self.log.write(json.dumps(entry) + "\n")
        self.log.flush()
        if reply:
            os.write(self.master, reply)

    def feed(self, data: bytes):
        self.buf += data
        while True:
            start = self.buf.find(b"\xf7")
            if start < 0:
                self.buf = b""
                return
            self.buf = self.buf[start:]
            if len(self.buf) < 7:
                return
            cmd, length, c8, c16 = struct.unpack_from("<BHBH", self.buf, 1)
            if c8 != crc8(self.buf[1:4]) or length > 256:
                self.buf = self.buf[1:]
                continue
            if len(self.buf) < 7 + length:
                return
            payload = self.buf[7 : 7 + length]
            self.buf = self.buf[7 + length :]
            if c16 == crc16(payload):
                self.handle(cmd, payload)


def main():
    counts = [int(c) for c in sys.argv[1].split(",")]
    version = tuple(int(v) for v in (sys.argv[3] if len(sys.argv) > 3 else "4.4.6").split("."))
    log = open(sys.argv[2], "w")  # noqa: SIM115
    ports = [Port(i + 1, n, version, log) for i, n in enumerate(counts)]
    print(json.dumps([p.device for p in ports]), flush=True)
    by_fd = {p.master: p for p in ports}
    while True:
        readable, _, _ = select.select(list(by_fd), [], [])
        for fd in readable:
            try:
                by_fd[fd].feed(os.read(fd, 4096))
            except OSError:
                pass  # the node closed the port


if __name__ == "__main__":
    main()
