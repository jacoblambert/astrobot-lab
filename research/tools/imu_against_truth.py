#!/usr/bin/env python3
"""
Compare a fixture's IMU samples with what the ground truth says the IMU should have measured.

  python3 research/tools/imu_against_truth.py <fixture.alf> [seconds]

Expected angular rate and specific force come from differentiating the ground-truth base pose
(60 Hz) at the IMU's mount. Reports, per axis: bias and noise of the difference, the scale
between the two, and the time shift that aligns them best.
"""
import struct
import sys

import numpy as np

sys.path.insert(0, __file__.rsplit('/', 1)[0])
from score_replay import matrix  # noqa: E402


def load(path, limit):
    imu, truth = [], []
    with open(path, 'rb') as f:
        assert f.read(4) == b'ALF1'
        header = struct.unpack('<d7d7d', f.read(120))
        while True:
            tag = f.read(1)
            if not tag:
                break
            if tag[0] == 1:
                imu.append(struct.unpack('<7d', f.read(56)))
            elif tag[0] == 2:
                _, count = struct.unpack('<dI', f.read(12))
                f.seek(16 * count, 1)
            else:
                v = struct.unpack('<8d', f.read(64))
                if tag[0] == 3:
                    truth.append(v)
            if imu and imu[-1][0] - imu[0][0] > limit:
                break
    return header[0], matrix(header[1:8]), np.array(imu), np.array(truth)


def main():
    gravity, base_from_imu, imu, truth = load(
        sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 1e9)
    t = truth[:, 0]
    poses = np.array([matrix(v[1:]) @ base_from_imu for v in truth])   # world <- IMU
    p, r = poses[:, :3, 3], poses[:, :3, :3]
    dt = np.median(np.diff(t))
    # Central differences at the ground-truth times.
    acc = (p[2:] - 2 * p[1:-1] + p[:-2]) / dt ** 2
    force = np.einsum('nji,nj->ni', r[1:-1], acc + np.array([0, 0, gravity]))
    spin = np.einsum('nji,njk->nik', r[:-2], r[2:])      # R(t-dt)^T R(t+dt)
    rate = np.stack([spin[:, 2, 1] - spin[:, 1, 2], spin[:, 0, 2] - spin[:, 2, 0],
                     spin[:, 1, 0] - spin[:, 0, 1]], axis=1) / (4 * dt)
    te = t[1:-1]
    print(f'{len(imu)} IMU samples, period {np.median(np.diff(imu[:, 0])) * 1e3:.2f} ms; '
          f'ground truth period {dt * 1e3:.2f} ms; IMU stamp - nearest truth stamp: '
          f'{np.median(imu[:, 0] - te[np.clip(np.searchsorted(te, imu[:, 0]), 0, len(te) - 1)]) * 1e3:+.2f} ms')
    for name, measured, expected, unit in (('gyro', imu[:, 1:4], rate, 'rad/s'),
                                           ('accel', imu[:, 4:7], force, 'm/s2')):
        best = None
        for shift in np.arange(-3, 3.01, 0.25):   # in samples
            e = np.stack([np.interp(imu[:, 0] - shift * dt, te, expected[:, k])
                          for k in range(3)], axis=1)
            d = measured - e
            cost = np.sqrt((d ** 2).mean())
            if best is None or cost < best[0]:
                best = (cost, shift, d, e)
        e0 = np.stack([np.interp(imu[:, 0], te, expected[:, k]) for k in range(3)], axis=1)
        d0 = measured - e0
        print(f'{name}: difference at zero shift rms {np.sqrt((d0 ** 2).mean()):.4f} {unit}; best '
              f'shift {best[1] * dt * 1e3:+.1f} ms (measured later is +) gives {best[0]:.4f}')
        d, e = best[2], best[3]
        for k, axis in enumerate('xyz'):
            scale = (measured[:, k] * e[:, k]).sum() / max(1e-12, (e[:, k] ** 2).sum())
            print(f'  {axis}: mean {d[:, k].mean():+.5f}  rms {d[:, k].std():.5f}  max '
                  f'{np.abs(d[:, k]).max():.4f}   measured: std {measured[:, k].std():.4f} max '
                  f'{np.abs(measured[:, k]).max():.3f}   expected: std {e[:, k].std():.4f} max '
                  f'{np.abs(e[:, k]).max():.3f}   scale {scale:.4f}')
    norm = np.linalg.norm(imu[:, 4:7], axis=1)
    print(f'accelerometer norm: mean {norm.mean():.4f}, std {norm.std():.4f}, min '
          f'{norm.min():.3f}, max {norm.max():.3f} (gravity {gravity})')


if __name__ == '__main__':
    main()
