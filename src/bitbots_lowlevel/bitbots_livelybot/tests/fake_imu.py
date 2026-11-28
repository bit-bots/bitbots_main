"""Emulated Yesense IMU for tests of yesense_imu_node without hardware.

Creates a pseudo terminal, prints its device path and sends frames with acceleration, angular velocity and Euler
angles of a robot standing upright (with a little noise) at the given rate.

    python fake_imu.py [rate in Hz]
"""

import os
import random
import struct
import sys
import time
import tty


def item(item_id: int, values: list[float]) -> bytes:
    return bytes([item_id, 4 * len(values)]) + b"".join(struct.pack("<i", round(v * 1e6)) for v in values)


def frame(tid: int, payload: bytes) -> bytes:
    body = struct.pack("<HB", tid, len(payload)) + payload
    ck1 = ck2 = 0
    for b in body:
        ck1 = (ck1 + b) & 0xFF
        ck2 = (ck2 + ck1) & 0xFF
    return b"\x59\x53" + body + bytes([ck1, ck2])


def main():
    rate = float(sys.argv[1]) if len(sys.argv) > 1 else 200.0
    master, slave = os.openpty()
    tty.setraw(master)
    print(os.ttyname(slave), flush=True)
    tid = 1
    while True:
        noise = lambda s: random.gauss(0.0, s)  # noqa: E731
        payload = (
            item(0x10, [noise(0.02), noise(0.02), 9.81 + noise(0.02)])  # m/s²
            + item(0x20, [noise(0.1), noise(0.1), noise(0.1)])  # deg/s
            + item(0x40, [noise(0.05), noise(0.05), 10.0 + noise(0.05)])  # pitch, roll, yaw in deg
        )
        os.write(master, frame(tid, payload))
        tid = tid % 60000 + 1
        time.sleep(1.0 / rate)


if __name__ == "__main__":
    main()
