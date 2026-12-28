#!/usr/bin/env python3
"""
What moment does each 60-degree sector of an OmniLRS sweep show?

  python3 research/tools/lidar_timing.py <fixture.alf> [seconds]

With the ground-truth pose, sweeps taken while the rover barely turns build a reference map.
Sweeps taken during turns are then placed in that map under several hypotheses about the time
of a sector's points, and the point-to-plane misfit tells them apart:
  snapshot +k : every point of the sector at its stamp + k ticks (k = -1, 0, 1)
  swept fwd   : azimuth sweeps through the sector during the tick after its stamp
  swept back  : ... during the tick before its stamp
Also prints the misfit of slow sweeps (range noise plus map thickness) by range.
"""
import struct
import sys

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, __file__.rsplit('/', 1)[0])
from score_replay import matrix  # noqa: E402

TICK = 1.0 / 60.0


def read(path, limit):
    sweeps, truth = [], []
    with open(path, 'rb') as f:
        assert f.read(4) == b'ALF1'
        header = struct.unpack('<d7d7d', f.read(120))
        while True:
            tag = f.read(1)
            if not tag:
                break
            if tag[0] == 1:
                f.seek(56, 1)
            elif tag[0] == 2:
                t, count = struct.unpack('<dI', f.read(12))
                xyz = np.frombuffer(f.read(12 * count), '<f4').reshape(-1, 3)
                offsets = np.frombuffer(f.read(4 * count), '<f4')
                sweeps.append((t, xyz[::4].astype(float), offsets[::4].astype(float)))
            else:
                v = struct.unpack('<8d', f.read(64))
                if tag[0] == 3:
                    truth.append(v)
            if truth and truth[-1][0] - truth[0][0] > limit:
                break
    return matrix(header[8:15]), sweeps, np.array(truth)


def main():
    base_from_lidar, sweeps, truth = read(
        sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 400.0)
    tt = truth[:, 0]
    poses = np.array([matrix(v[1:]) @ base_from_lidar for v in truth])     # world <- lidar
    yaw = np.unwrap(np.arctan2(poses[:, 1, 0], poses[:, 0, 0]))
    rate = np.gradient(yaw, tt)

    def place(xyz, times):
        """Points at their own times, pose interpolated linearly between ticks."""
        i = np.clip(np.searchsorted(tt, times) - 1, 0, len(tt) - 2)
        w = ((times - tt[i]) / (tt[i + 1] - tt[i]))[:, None]
        a = np.einsum('nij,nj->ni', poses[i, :3, :3], xyz) + poses[i, :3, 3]
        b = np.einsum('nij,nj->ni', poses[i + 1, :3, :3], xyz) + poses[i + 1, :3, 3]
        return (1 - w) * a + w * b

    def rate_at(t):
        return rate[int(np.clip(np.searchsorted(tt, t), 0, len(tt) - 1))]

    # Reference map from the sweeps with (almost) no turning.
    cells = {}
    slow = [s for s in sweeps if abs(rate_at(s[0] + 0.04)) < 0.01 and tt[2] < s[0] < tt[-8]]
    turning = [s for s in sweeps if abs(rate_at(s[0] + 0.04)) > 0.25 and tt[2] < s[0] < tt[-8]]
    for t, xyz, off in slow[::2]:
        w = place(xyz, t + off)
        for key, p in zip(map(tuple, np.floor(w / 0.05).astype(int)), w):
            cells.setdefault(key, p)
    reference = np.array(list(cells.values()))
    tree = cKDTree(reference)
    print(f'{len(sweeps)} sweeps: {len(slow)} slow (reference of {len(reference)} points), '
          f'{len(turning)} turning faster than 0.25 rad/s')

    def misfit(world):
        """Point-to-plane distance to the reference, per point (nan where no plane)."""
        d, idx = tree.query(world, k=8, distance_upper_bound=0.4)
        out = np.full(len(world), np.nan)
        ok = np.isfinite(d[:, -1])
        neighbours = reference[idx[ok]]
        centre = neighbours.mean(axis=1)
        _, _, vt = np.linalg.svd(neighbours - centre[:, None, :])
        normal = vt[:, 2, :]
        out[ok] = np.abs(np.einsum('ni,ni->n', world[ok] - centre, normal))
        return out

    def within(off, xyz):
        """Fraction of the way through its 60-degree sector, by azimuth, per point."""
        az = np.unwrap(np.arctan2(xyz[:, 1], xyz[:, 0]))
        frac = np.zeros(len(xyz))
        for o in np.unique(off):
            m = off == o
            a = np.unwrap(az[m])
            frac[m] = (a - a.min()) / max(1e-9, a.max() - a.min())
        return frac

    hypotheses = {
        'snapshot -1 tick': lambda t, xyz, off: t + off - TICK,
        'snapshot  0     ': lambda t, xyz, off: t + off,
        'snapshot +1 tick': lambda t, xyz, off: t + off + TICK,
        'swept forward   ': lambda t, xyz, off: t + off + TICK * within(off, xyz),
        'swept backward  ': lambda t, xyz, off: t + off - TICK * (1 - within(off, xyz)),
    }
    print('turning sweeps, points beyond 3 m (where a timing error shows): misfit rms / median, m')
    for name, when in hypotheses.items():
        values = []
        for t, xyz, off in turning[::3]:
            far = np.linalg.norm(xyz, axis=1) > 3.0
            values.append(misfit(place(xyz[far], when(t, xyz, off)[far])))
        v = np.concatenate(values)
        v = v[np.isfinite(v)]
        print(f'  {name}: {np.sqrt((v ** 2).mean()):.4f} / {np.median(v):.4f}   ({len(v)} points)')
    print('slow sweeps not used for the reference: misfit by range (noise + map thickness)')
    values, ranges = [], []
    for t, xyz, off in slow[1::20]:
        values.append(misfit(place(xyz, t + off)))
        ranges.append(np.linalg.norm(xyz, axis=1))
    v, r = np.concatenate(values), np.concatenate(ranges)
    for lo, hi in ((0, 2), (2, 4), (4, 8), (8, 15), (15, 30)):
        m = (r >= lo) & (r < hi) & np.isfinite(v)
        if m.sum() > 50:
            print(f'  {lo:2d}-{hi:2d} m: rms {np.sqrt((v[m] ** 2).mean()):.4f}  median '
                  f'{np.median(v[m]):.4f}  ({m.sum()} points)')


if __name__ == '__main__':
    main()
