#!/usr/bin/env python3
"""
Split the error of a lio_replay run against the fixture's ground truth into what a wrong lever
arm, a time offset and a heading offset would each explain, and look at the ground truth itself.

  python3 research/tools/error_sources.py <fixture.alf> <replay.csv>

Model of the start-anchored position error, in the world frame:
  e(t) = (R(t) - R(t0)) * lever            a point other than the one the ground truth follows
       + v(t) * dt                         estimate and ground truth stamped dt apart
       + residual                          drift, noise
`lever` (base frame, m) and `dt` (s) are fitted by least squares over the whole run.
"""
import sys

import numpy as np

sys.path.insert(0, __file__.rsplit('/', 1)[0])
from score_replay import load_fixture, matrix  # noqa: E402


def yaw(r):
    return np.arctan2(r[1, 0], r[0, 0])


def main():
    _, truth, _ = load_fixture(sys.argv[1])
    rows = np.atleast_2d(np.loadtxt(sys.argv[2], delimiter=','))
    tt = np.array([t for t, _ in truth])
    tp = np.array([p[:3, 3] for _, p in truth])
    tr = np.array([p[:3, :3] for _, p in truth])

    # The ground truth itself.
    dt = np.diff(tt)
    speed = np.linalg.norm(np.diff(tp, axis=0), axis=1) / np.maximum(dt, 1e-9)
    still = speed < 1e-4
    print(f'ground truth: {len(tt)} poses, period {np.median(dt) * 1e3:.2f} ms '
          f'(min {dt.min() * 1e3:.2f}, max {dt.max() * 1e3:.2f}), '
          f'speed max {speed.max():.3f} m/s, standing {100 * still.mean():.0f} % of the time')
    accel = np.diff(speed) / np.maximum(dt[1:], 1e-9)
    print(f'  speed step between consecutive poses: rms {np.sqrt((np.diff(speed) ** 2).mean()):.4f}'
          f' m/s, max {np.abs(np.diff(speed)).max():.3f} m/s (acceleration max '
          f'{np.abs(accel).max():.1f} m/s2)')
    first_move = np.argmax(speed > 0.01)
    rest = tp[:first_move]
    if len(rest) > 10:
        print(f'  before the first move ({len(rest)} poses): position spread '
              f'{np.ptp(rest, axis=0).max() * 1e3:.2f} mm, height settles by '
              f'{(rest[-1, 2] - rest[0, 2]) * 1e3:+.2f} mm')

    def truth_at(t):
        i = int(np.clip(np.searchsorted(tt, t), 1, len(tt) - 1))
        w = (t - tt[i - 1]) / max(1e-9, tt[i] - tt[i - 1])
        v = (tp[i] - tp[i - 1]) / max(1e-9, tt[i] - tt[i - 1])
        return (1 - w) * tp[i - 1] + w * tp[i], tr[i - 1] if w < 0.5 else tr[i], v

    for name, cols in (('odom', slice(10, 17)), ('map', slice(3, 10))):
        est = [(r[0], matrix(r[cols])) for r in rows if tt[0] <= r[0] <= tt[-1]]
        p0, r0, _ = truth_at(est[0][0])
        first = np.eye(4)
        first[:3, :3], first[:3, 3] = r0, p0
        world_from_frame = first @ np.linalg.inv(est[0][1])
        a, b, yaws, tilts = [], [], [], []
        for t, pose in est:
            p, r, v = truth_at(t)
            w = world_from_frame @ pose
            e = w[:3, 3] - p
            a.append(np.hstack([r - r0, v.reshape(3, 1)]))
            b.append(e)
            d = w[:3, :3] @ r.T
            yaws.append(yaw(d))
            tilts.append(np.arccos(np.clip(d[2, 2], -1, 1)))
        a, b = np.vstack(a), np.hstack(b)
        e = b.reshape(-1, 3)
        yaws, tilts = np.degrees(np.array(yaws)), np.degrees(np.array(tilts))
        rms = lambda x: np.sqrt((np.linalg.norm(x.reshape(-1, 3)[:, :2], axis=1) ** 2).mean())  # noqa: E731
        print(f'{name}: error xy rms {rms(b):.4f} m, max '
              f'{np.linalg.norm(e[:, :2], axis=1).max():.4f} m')
        for label, columns in (('lever arm', [0, 1, 2]), ('time offset', [3]),
                               ('lever arm + time offset', [0, 1, 2, 3])):
            x, *_ = np.linalg.lstsq(a[:, columns], b, rcond=None)
            left = b - a[:, columns] @ x
            fitted = ', '.join(
                (f'lever ({x[0]:+.4f}, {x[1]:+.4f}, {x[2]:+.4f}) m' if columns[:3] == [0, 1, 2]
                 else '',
                 f'dt {x[-1] * 1e3:+.1f} ms' if 3 in columns else ''))
            print(f'  fitting {label:24s}: left {rms(left):.4f} m rms   {fitted.strip(", ")}')
        print(f'  heading error: mean {yaws.mean():+.3f} deg, rms {np.sqrt((yaws ** 2).mean()):.3f}, '
              f'end {yaws[-1]:+.3f}, max {np.abs(yaws).max():.3f};  tilt error max '
              f'{tilts.max():.3f} deg')
        n = len(e) // 4
        quarters = [np.linalg.norm(e[i * n:(i + 1) * n, :2], axis=1).mean() for i in range(4)]
        print('  mean error by quarter of the run: ' + '  '.join(f'{q:.4f}' for q in quarters))


if __name__ == '__main__':
    main()
