#!/usr/bin/env python3
"""
Rewrite the accelerometer samples of a fixture, in place, to undo the simulator's one-tick lag.

  python3 research/tools/align_fixture_imu.py <fixture.alf>     (work on a copy)

Measured with imu_against_truth.py: an OmniLRS IMU sample stamped t carries the angular rate of
[t - dt, t] (centred half a tick back) and the specific force of one tick earlier (centred a
whole tick back). Sample k then gets the mean of accelerations k and k+1, which is centred on
the same interval as its angular rate.
"""
import struct
import sys

import numpy as np


def main():
    offsets, accel = [], []
    with open(sys.argv[1], 'r+b') as f:
        assert f.read(4) == b'ALF1'
        f.seek(120, 1)
        while True:
            tag = f.read(1)
            if not tag:
                break
            if tag[0] == 1:
                offsets.append(f.tell() + 32)
                accel.append(struct.unpack('<7d', f.read(56))[4:7])
            elif tag[0] == 2:
                _, count = struct.unpack('<dI', f.read(12))
                f.seek(16 * count, 1)
            else:
                f.seek(64, 1)
        accel = np.array(accel)
        accel[:-1] = 0.5 * (accel[:-1] + accel[1:])
        for offset, a in zip(offsets, accel):
            f.seek(offset)
            f.write(struct.pack('<3d', *a))
    print(f'{len(offsets)} IMU samples realigned')


if __name__ == '__main__':
    main()
