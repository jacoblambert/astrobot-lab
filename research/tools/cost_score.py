#!/usr/bin/env python3
"""
Cost layer of the 0.2 ground map against the simulator's scene and the path actually driven.

  open ground     cells farther than --margin from every rock box: share free / costly / lethal,
                  lethal cells by reason
  rocks           by true height, for rocks the rover passed within --near m: lethal / costly /
                  free (the highest cost inside the rock's box)
  driven          cells under the rover's centre line and wheel tracks: how many were lethal

  cost_score.py <map prefix> <sim dir> <fixture.alf> [--label name] [--json out.jsonl]
"""
import argparse
import json

import numpy as np

from terrain_score import CELL, Fixture, Terrain

BINS = [(0.0, 0.05), (0.05, 0.08), (0.08, 0.10), (0.10, 0.13), (0.13, 0.20), (0.20, 9.0)]
REASONS = ['unknown', 'ground', 'low', 'step', 'slope', 'drop', 'flank']
WHEEL_Y = 0.285


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('prefix')
    parser.add_argument('sim_dir')
    parser.add_argument('fixture')
    parser.add_argument('--margin', type=float, default=0.30, help='m around a rock box')
    parser.add_argument('--near', type=float, default=4.0, help='m: rocks the rover passed within')
    parser.add_argument('--label')
    parser.add_argument('--json')
    args = parser.parse_args()
    meta = json.load(open(args.prefix + '.json'))
    names = meta['layers']
    shape = (meta['height'], meta['width'])
    layers = np.fromfile(args.prefix + '.bin', dtype='<f4').reshape(len(names), *shape)
    cost_map, reason_map = layers[names.index('cost')], layers[names.index('reason')]
    terrain = Terrain(args.sim_dir, rock_margin=args.margin)
    scene = json.load(open(f'{args.sim_dir}/natural_scene.json'))

    iy, ix = np.nonzero(cost_map < 255)
    origin, resolution = meta['origin'], meta['resolution']
    local = np.stack([origin[0] + (ix + 0.5) * resolution, origin[1] + (iy + 0.5) * resolution,
                      np.zeros(len(ix)), np.ones(len(ix))], axis=1)
    world = (np.array(meta['world_from_map']).reshape(4, 4) @ local.T).T[:, :2]
    cell, valid = terrain.cells(world)
    cost = np.full(terrain.shape, np.nan)
    reason = np.zeros(terrain.shape, dtype=int)
    rows, cols = np.unravel_index(cell[valid], terrain.shape)
    cost[rows, cols] = cost_map[iy[valid], ix[valid]]
    reason[rows, cols] = reason_map[iy[valid], ix[valid]].astype(int)
    known = np.isfinite(cost)

    # t, x y z, quaternion x y z w
    truth = np.array([[t, *p] for t, p in Fixture(args.fixture).truth])
    xy = truth[::6, 1:3]
    q = truth[::6, 4:8]
    yaw = np.arctan2(2 * (q[:, 3] * q[:, 2] + q[:, 0] * q[:, 1]), 1 - 2 * (q[:, 1] ** 2 + q[:, 2] ** 2))
    left = np.stack([-np.sin(yaw), np.cos(yaw)], axis=1)

    # Distance of every cell to the path (coarse: the nearest of the sampled poses).
    gy, gx = np.nonzero(known)
    centres = terrain.origin + (np.stack([gx, gy], axis=1) + 0.5) * CELL
    step = max(1, len(xy) // 2000)
    near = np.full(len(centres), np.inf)
    for p in xy[::step]:
        near = np.minimum(near, np.hypot(*(centres - p).T))
    distance = np.full(terrain.shape, np.inf)
    distance[gy, gx] = near

    out = {'label': args.label or args.prefix}
    open_ground = known & ~terrain.rock
    print(f"{out['label']}: {int(known.sum())} known cells, {int(open_ground.sum())} open")
    for name, mask in (('all', open_ground), (f'within {args.near:.0f} m of the path',
                                              open_ground & (distance < args.near))):
        n = max(1, int(mask.sum()))
        c = cost[mask]
        lethal = {REASONS[k]: int(((c == 100) & (reason[mask] == k)).sum()) for k in range(3, 7)}
        out[f'open {name}'] = dict(cells=int(mask.sum()), free=float((c == 0).mean()),
                                   costly_over_30=int(((c > 30) & (c < 100)).sum()), lethal=lethal)
        print(f'  open ground, {name}: {n} cells; free {100 * (c == 0).mean():.1f} %, costly '
              f'{100 * ((c > 0) & (c < 100)).mean():.1f} % (over 30: {int(((c > 30) & (c < 100)).sum())}), '
              f'lethal {int((c == 100).sum())} {lethal}')

    rocks = []
    for obj in scene['objects']:
        lo = np.maximum(np.floor((np.array(obj['minimum'][:2]) - terrain.origin) / CELL).astype(int), 0)
        hi = np.ceil((np.array(obj['maximum'][:2]) - terrain.origin) / CELL).astype(int)
        box = (slice(lo[1], hi[1]), slice(lo[0], hi[0]))
        if not known[box].any() or known[box].mean() < 0.3:
            continue
        centre = (np.array(obj['minimum'][:2]) + np.array(obj['maximum'][:2])) / 2
        if np.hypot(*(xy - centre).T).min() > args.near:
            continue
        proud = obj['maximum'][2] - np.nanmedian(terrain.z[box])
        rocks.append((proud, np.nanmax(cost[box])))
    rocks = np.array(rocks).reshape(-1, 2)
    out['rocks'] = {}
    print(f'  rocks passed within {args.near:.0f} m, by true height: lethal / costly / free')
    for a, b in BINS:
        r = rocks[(rocks[:, 0] >= a) & (rocks[:, 0] < b), 1]
        row = [int((r == 100).sum()), int(((r > 0) & (r < 100)).sum()), int((r == 0).sum())]
        out['rocks'][f'{a:.2f}-{b:.2f}'] = row
        print(f'    {a:.2f}-{b:.2f} m: {row[0]:3d} / {row[1]:3d} / {row[2]:3d}')

    driven = np.zeros(terrain.shape, dtype=bool)
    for offset in (-WHEEL_Y, 0.0, WHEEL_Y):
        c, ok = terrain.cells(xy + offset * left)
        driven.flat[c[ok]] = True
    driven &= known
    d = cost[driven]
    by = {REASONS[k]: int(((d == 100) & (reason[driven] == k)).sum()) for k in range(3, 7)}
    out['driven'] = dict(cells=int(driven.sum()), lethal=int((d == 100).sum()), by=by,
                         costly=int(((d > 0) & (d < 100)).sum()))
    print(f"  driven (centre line and wheel tracks): {int(driven.sum())} cells, lethal "
          f"{int((d == 100).sum())} {by}, costly {out['driven']['costly']}")
    if args.json:
        with open(args.json, 'a') as f:
            f.write(json.dumps(out) + '\n')


if __name__ == '__main__':
    main()
