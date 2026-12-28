#!/usr/bin/env python3
"""
Obstacle detection of the 0.2 ground map against the simulator's rocks, per height threshold.

A cell is called an obstacle when its relief (highest return above the estimated ground) exceeds a
threshold. Against the scene (natural_scene.json boxes, clearance_tile.npz terrain):

  false alarms  cells called obstacle on open ground (farther than --margin from every rock box),
                as a share of the open cells seen and as a count of separate blobs
  rocks found   rocks with a called cell inside their box, by how far the rock stands above the
                ground around it (box top minus the terrain under the box)

  rock_score.py <map prefix> <sim dir> [--label name] [--json out.jsonl]
"""
import argparse
import json

import numpy as np
from scipy import ndimage

from terrain_score import CELL, Terrain

THRESHOLDS = [0.02, 0.03, 0.04, 0.05, 0.06, 0.08, 0.10]
BINS = [(0.0, 0.03), (0.03, 0.05), (0.05, 0.08), (0.08, 0.12), (0.12, 0.20), (0.20, 9.0)]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('prefix')
    parser.add_argument('sim_dir')
    parser.add_argument('--margin', type=float, default=0.25, help='m around a rock box')
    parser.add_argument('--robust', action='store_true',
                        help='relief from the mean and spread of a cell, capped by its highest return')
    parser.add_argument('--label')
    parser.add_argument('--json')
    args = parser.parse_args()
    meta = json.load(open(args.prefix + '.json'))
    names = meta['layers']
    shape = (meta['height'], meta['width'])
    layers = np.fromfile(args.prefix + '.bin', dtype='<f4').reshape(len(names), *shape)
    ground, relief = layers[names.index('ground')], layers[names.index('relief')]
    weight = layers[names.index('weight')]
    if args.robust:
        mean, spread = layers[names.index('height')], layers[names.index('spread')]
        relief = np.maximum(0.0, np.minimum(relief, mean + 2.0 * spread - ground))
    terrain = Terrain(args.sim_dir, rock_margin=args.margin)
    scene = json.load(open(f'{args.sim_dir}/natural_scene.json'))

    # Every map cell that has a ground and was itself seen, put in the world.
    iy, ix = np.nonzero(np.isfinite(ground) & (weight > 0))
    origin, resolution = meta['origin'], meta['resolution']
    local = np.stack([origin[0] + (ix + 0.5) * resolution, origin[1] + (iy + 0.5) * resolution,
                      np.zeros(len(ix)), np.ones(len(ix))], axis=1)
    world = (np.array(meta['world_from_map']).reshape(4, 4) @ local.T).T[:, :2]
    cell, valid = terrain.cells(world)
    seen = np.full(terrain.shape, np.nan)        # relief on the world grid
    rows, cols = np.unravel_index(cell[valid], terrain.shape)
    seen[rows, cols] = relief[iy[valid], ix[valid]]
    known = np.isfinite(seen)
    open_ground = known & ~terrain.rock

    rocks = []
    for obj in scene['objects']:
        lo = np.floor((np.array(obj['minimum'][:2]) - terrain.origin) / CELL).astype(int)
        hi = np.ceil((np.array(obj['maximum'][:2]) - terrain.origin) / CELL).astype(int)
        lo = np.maximum(lo, 0)
        box = (slice(lo[1], hi[1]), slice(lo[0], hi[0]))
        if not known[box].any() or known[box].mean() < 0.3:
            continue    # not seen, or hardly
        proud = obj['maximum'][2] - np.nanmedian(terrain.z[box])
        rocks.append((proud, np.nanmax(seen[box])))
    rocks = np.array(rocks).reshape(-1, 2)

    out = {'label': args.label or args.prefix, 'open_cells': int(open_ground.sum()),
           'rocks_seen': len(rocks), 'thresholds': {}}
    print(f"{out['label']}: {out['open_cells']} open cells, {len(rocks)} rocks seen "
          f"(standing {np.round(np.sort(rocks[:, 0]), 2).tolist() if len(rocks) < 12 else ''}"
          f" min {rocks[:, 0].min():.2f} median {np.median(rocks[:, 0]):.2f} m)")
    print('  open-ground relief: p50 %.1f  p95 %.1f  p99 %.1f  p99.9 %.1f  max %.1f mm' % tuple(
        1e3 * np.percentile(seen[open_ground], [50, 95, 99, 99.9, 100])))
    header = '  threshold  false cells   share   blobs(>=2 cells)  rocks found by height: ' + \
        '  '.join(f'{a:.2f}-{b:.2f}' if b < 9 else f'>{a:.2f}' for a, b in BINS)
    print(header)
    for threshold in THRESHOLDS:
        false = open_ground & (seen > threshold)
        labels, count = ndimage.label(false, structure=np.ones((3, 3)))
        sizes = ndimage.sum(false, labels, range(1, count + 1)) if count else np.array([])
        blobs = int((sizes >= 2).sum())
        found = []
        for a, b in BINS:
            inside = (rocks[:, 0] >= a) & (rocks[:, 0] < b)
            found.append((int((rocks[inside, 1] > threshold).sum()), int(inside.sum())))
        out['thresholds'][f'{threshold:.2f}'] = {
            'false_cells': int(false.sum()), 'false_share': float(false.sum() / open_ground.sum()),
            'false_blobs': blobs, 'found': found}
        print(f'  {threshold:8.2f}  {int(false.sum()):10d}  {100 * false.sum() / open_ground.sum():6.3f}%'
              f'  {blobs:8d}          ' + '      '.join(f'{f:3d}/{n:<3d}' for f, n in found))
    if args.json:
        with open(args.json, 'a') as f:
            f.write(json.dumps(out) + '\n')


if __name__ == '__main__':
    main()
