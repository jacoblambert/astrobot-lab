#!/usr/bin/env python3
"""
Score a lio_replay output against the ground truth in its fixture, beside the 0.1 SLAM pose.

  python3 research/tools/score_replay.py <fixture.alf> <replay.csv>

Each estimate is tied to the ground truth at its own first pose (position and attitude), as a
rover that starts at a surveyed home would be; nothing is fitted over the trajectory.
"""
import struct
import sys

import numpy as np


def matrix(v):
    x, y, z, qx, qy, qz, qw = v
    n = np.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    qx, qy, qz, qw = qx / n, qy / n, qz / n, qw / n
    t = np.eye(4)
    t[:3, :3] = [[1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
                 [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
                 [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)]]
    t[:3, 3] = [x, y, z]
    return t


def load_fixture(path):
    """Return (base_from_imu, ground truth, reference): poses as lists of (t, 4x4)."""
    poses = {3: [], 4: []}
    with open(path, 'rb') as f:
        if f.read(4) != b'ALF1':
            sys.exit('not a fixture')
        header = struct.unpack('<d7d7d', f.read(120))
        while True:
            tag = f.read(1)
            if not tag:
                break
            if tag[0] == 1:
                f.seek(56, 1)
            elif tag[0] == 2:
                _, count = struct.unpack('<dI', f.read(12))
                f.seek(16 * count, 1)
            else:
                v = struct.unpack('<8d', f.read(64))
                poses[tag[0]].append((v[0], matrix(v[1:])))
    return matrix(header[1:8]), poses[3], poses[4]


def score(name, estimate, truth):
    """estimate, truth: lists of (t, base pose). Prints one line, returns the error series."""
    tt = np.array([t for t, _ in truth])
    tp = np.array([p[:3, 3] for _, p in truth])
    estimate = [(t, p) for t, p in estimate if tt[0] <= t <= tt[-1]]
    if len(estimate) < 2:
        print(f'{name:10s} no overlap with the ground truth')
        return None

    def truth_at(t):
        i = int(np.clip(np.searchsorted(tt, t), 1, len(tt) - 1))
        w = (t - tt[i - 1]) / max(1e-9, tt[i] - tt[i - 1])
        pose = truth[i - 1][1].copy() if w < 0.5 else truth[i][1].copy()
        pose[:3, 3] = (1 - w) * tp[i - 1] + w * tp[i]
        return pose

    world_from_frame = truth_at(estimate[0][0]) @ np.linalg.inv(estimate[0][1])
    errors, distance, previous = [], 0.0, None
    for t, pose in estimate:
        truth_pose = truth_at(t)
        if previous is not None:
            distance += np.linalg.norm(truth_pose[:3, 3] - previous)
        previous = truth_pose[:3, 3]
        errors.append((world_from_frame @ pose)[:3, 3] - truth_pose[:3, 3])
    errors = np.array(errors)
    xy = np.linalg.norm(errors[:, :2], axis=1)
    print(f'{name:10s} {estimate[-1][0] - estimate[0][0]:7.1f} s  {distance:7.1f} m  '
          f'error xy: final {xy[-1]:.3f} m ({100 * xy[-1] / max(distance, 1e-6):.2f} %)  '
          f'max {xy.max():.3f}  rms {np.sqrt((xy ** 2).mean()):.3f}   '
          f'z: final {errors[-1, 2]:+.3f}  max {np.abs(errors[:, 2]).max():.3f}   '
          f'poses {len(estimate)}')
    return xy


def main():
    base_from_imu, truth, reference = load_fixture(sys.argv[1])
    if len(truth) < 2:
        sys.exit('no ground truth in the fixture')
    rows = np.atleast_2d(np.loadtxt(sys.argv[2], delimiter=','))
    lio = [(r[0], matrix(r[3:10])) for r in rows]
    odom = [(r[0], matrix(r[10:17])) for r in rows]
    imu_from_base = np.linalg.inv(base_from_imu)
    score('lio map', lio, truth)
    score('lio odom', odom, truth)
    if reference:
        score('0.1 slam', [(t, p @ imu_from_base) for t, p in reference], truth)
    health = rows[:, 1].astype(int)
    print(f'health: tracking {np.sum(health == 1)}  degenerate {np.sum(health == 2)}  '
          f'lost {np.sum(health == 3)}   epochs {int(rows[-1, 2])}   keyframes '
          f'{int(rows[-1, 18])}   closures {int(rows[-1, 19])} accepted {int(rows[-1, 20])} '
          f'rejected   ms/sweep mean {rows[:, 17].mean():.1f} max {rows[:, 17].max():.1f}')


if __name__ == '__main__':
    main()
