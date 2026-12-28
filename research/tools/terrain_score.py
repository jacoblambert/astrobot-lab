#!/usr/bin/env python3
"""Score an accumulated ground map of a recorded drive against the simulator's terrain.

One scorer for every method, so the 0.1 terrain, a plain accumulation of points and the 0.2
ground map are compared on the same numbers:

  thickness   spread (standard deviation) of the heights accumulated in a 0.1 m cell, measured
              about the true surface so a slope inside the cell does not count; rock-free ground
  height      error of the cell's ground height against the true surface (bias, RMS, 95 %, worst)
  coverage    cells with a ground height over the rock-free cells within `--radius` of the path

Methods (--method):
  points    every point of every sweep placed with the poses, per-cell moments (the reference:
            what the poses and the sensor allow, with unbounded evidence)
  layered   the 0.1 LayeredTerrain (ctypes, libastrobot_terrain_c.so): a rolling 20 m window with
            a 30 s lifetime; each cell is scored with the last ground height the window gave it
  groundmap the 0.2 ground map written by groundmap_replay (--map prefix: prefix.json and
            prefix.bin, with its own frame tie to the world)

Height errors are given twice: against the world (which includes the slow tilt and height drift
of the poses over the whole drive) and locally, after removing the mean error within 1 m of each
cell (what a traversability estimate sees).

Poses (--poses): truth | map | odom (lio_replay CSV, --csv) | reference (the 0.1 SLAM pose in the
fixture). Estimated frames are tied to the world at their first pose (the lio map frame by
position and heading only: it is level by itself).

  terrain_score.py <fixture.alf> <sim dir> --method points --poses truth
"""
import argparse
import json
import struct
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

CELL = 0.1


def matrix(v):
    out = np.eye(4)
    out[:3, :3] = Rotation.from_quat(v[3:7]).as_matrix()
    out[:3, 3] = v[:3]
    return out


class Fixture:
    """ALF1 fixture (research/tools/bag_to_fixture.py): header, poses, and sweeps on demand."""

    def __init__(self, path):
        self.path = path
        self.truth, self.reference, self.sweep_offsets = [], [], []
        with open(path, 'rb') as f:
            if f.read(4) != b'ALF1':
                sys.exit('not a fixture')
            header = struct.unpack('<d7d7d', f.read(120))
            self.base_from_imu = matrix(np.array(header[1:8]))
            self.base_from_lidar = matrix(np.array(header[8:15]))
            while True:
                tag = f.read(1)
                if not tag:
                    break
                if tag[0] == 1:
                    f.seek(56, 1)
                elif tag[0] == 2:
                    start, count = struct.unpack('<dI', f.read(12))
                    self.sweep_offsets.append((start, count, f.tell()))
                    f.seek(16 * count, 1)
                else:
                    v = np.array(struct.unpack('<8d', f.read(64)))
                    (self.truth if tag[0] == 3 else self.reference).append((v[0], v[1:]))

    def sweeps(self, stride=1):
        """Yield (start, xyz float32 Nx3 in the LiDAR frame, time offsets float32)."""
        with open(self.path, 'rb') as f:
            for start, count, offset in self.sweep_offsets[::stride]:
                f.seek(offset)
                xyz = np.frombuffer(f.read(12 * count), dtype='<f4').reshape(count, 3)
                offsets = np.frombuffer(f.read(4 * count), dtype='<f4')
                yield start, xyz, offsets


class Track:
    """Base poses over time in the world frame, interpolated (slerp, linear position)."""

    def __init__(self, stamps, poses7, world_from_frame=None):
        stamps = np.asarray(stamps)
        poses7 = np.asarray(poses7)
        keep = np.concatenate([[True], np.diff(stamps) > 0])
        self.t = stamps[keep]
        self.p = poses7[keep, :3]
        self.slerp = Slerp(self.t, Rotation.from_quat(poses7[keep, 3:7]))
        self.world_from_frame = np.eye(4) if world_from_frame is None else world_from_frame

    def covers(self, t0, t1):
        return self.t[0] <= t0 and t1 <= self.t[-1]

    def at(self, times):
        """4x4 world_from_base for each time."""
        times = np.clip(np.atleast_1d(times), self.t[0], self.t[-1])
        out = np.tile(np.eye(4), (len(times), 1, 1))
        out[:, :3, :3] = self.slerp(times).as_matrix()
        for c in range(3):
            out[:, c, 3] = np.interp(times, self.t, self.p[:, c])
        return self.world_from_frame @ out


def load_track(fixture, source, csv):
    truth = Track([t for t, _ in fixture.truth], [p for _, p in fixture.truth])
    if source == 'truth':
        return truth, truth
    if source == 'reference':
        if not fixture.reference:
            sys.exit('no reference poses in the fixture')
        imu_from_base = np.linalg.inv(fixture.base_from_imu)
        stamps = np.array([t for t, _ in fixture.reference])
        poses = np.array([matrix(p) @ imu_from_base for _, p in fixture.reference])
    else:
        rows = np.atleast_2d(np.loadtxt(csv, delimiter=','))
        stamps = rows[:, 0]
        cols = slice(3, 10) if source == 'map' else slice(10, 17)
        poses = np.array([matrix(r[cols]) for r in rows])
    poses7 = np.concatenate(
        [poses[:, :3, 3], Rotation.from_matrix(poses[:, :3, :3]).as_quat()], axis=1)
    keep = (stamps >= truth.t[0]) & (stamps <= truth.t[-1])
    stamps, poses7, poses = stamps[keep], poses7[keep], poses[keep]
    world_from_frame = truth.at(stamps[0])[0] @ np.linalg.inv(poses[0])
    if source == 'map':
        # The lio map frame is level by itself: tie position and heading, not tilt.
        first = truth.at(stamps[0])[0]
        yaw = (np.arctan2(first[1, 0], first[0, 0]) - np.arctan2(poses[0][1, 0], poses[0][0, 0]))
        world_from_frame = np.eye(4)
        world_from_frame[:3, :3] = Rotation.from_euler('z', yaw).as_matrix()
        world_from_frame[:3, 3] = first[:3, 3] - world_from_frame[:3, :3] @ poses[0][:3, 3]
    return Track(stamps, poses7, world_from_frame), truth


class Terrain:
    """The simulator's terrain: ground heights on a 0.1 m grid and the rocks' boxes."""

    def __init__(self, sim_dir, rock_margin=0.15):
        tile = np.load(f'{sim_dir}/clearance_tile.npz')
        xy, z = tile['xy'], tile['z']
        self.origin = xy.min(axis=0) - CELL / 2
        index = np.floor((xy - self.origin) / CELL).astype(int)
        self.shape = tuple(index.max(axis=0)[::-1] + 1)   # rows = y
        self.z = np.full(self.shape, np.nan)
        self.z[index[:, 1], index[:, 0]] = z
        self.rock = np.zeros(self.shape, dtype=bool)
        scene = json.load(open(f'{sim_dir}/natural_scene.json'))
        for obj in scene['objects']:
            lo = np.floor((np.array(obj['minimum'][:2]) - rock_margin - self.origin) / CELL)
            hi = np.ceil((np.array(obj['maximum'][:2]) + rock_margin - self.origin) / CELL)
            lo, hi = np.maximum(lo, 0).astype(int), hi.astype(int)
            self.rock[lo[1]:hi[1], lo[0]:hi[0]] = True

    def cells(self, xy):
        """(flat cell index, valid) of world positions."""
        index = np.floor((xy - self.origin) / CELL).astype(np.int64)
        valid = ((index >= 0) & (index < np.array(self.shape[::-1]))).all(axis=1)
        return index[:, 1] * self.shape[1] + index[:, 0], valid

    def height(self, xy):
        """True ground height at world positions (bilinear between cell centres)."""
        g = (xy - self.origin) / CELL - 0.5
        i = np.clip(np.floor(g).astype(int), 0, np.array(self.shape[::-1]) - 2)
        w = np.clip(g - i, 0.0, 1.0)
        z = self.z
        return ((1 - w[:, 0]) * (1 - w[:, 1]) * z[i[:, 1], i[:, 0]] +
                w[:, 0] * (1 - w[:, 1]) * z[i[:, 1], i[:, 0] + 1] +
                (1 - w[:, 0]) * w[:, 1] * z[i[:, 1] + 1, i[:, 0]] +
                w[:, 0] * w[:, 1] * z[i[:, 1] + 1, i[:, 0] + 1])


def placed(fixture, track, stride, max_range, bins=10):
    """Yield (stamp, world points Nx3, sensor position) per sweep, each point at its own pose."""
    for start, xyz, offsets in fixture.sweeps(stride):
        end = start + float(offsets.max())
        if not track.covers(start, end):
            continue
        near = np.einsum('ij,ij->i', xyz, xyz) < max_range ** 2
        xyz, offsets = xyz[near], offsets[near]
        edges = np.linspace(0.0, float(offsets.max()) + 1e-6, bins + 1)
        which = np.minimum(np.digitize(offsets, edges) - 1, bins - 1)
        world_from_lidar = track.at(start + 0.5 * (edges[:-1] + edges[1:])) @ fixture.base_from_lidar
        rotation = world_from_lidar[which, :3, :3]
        world = np.einsum('nij,nj->ni', rotation, xyz.astype(np.float64)) + world_from_lidar[which, :3, 3]
        yield end, world, world_from_lidar[-1, :3, 3]


def accumulate_points(fixture, track, terrain, stride, max_range):
    """Per-cell count, mean and spread of (height - true surface) over every point."""
    size = terrain.shape[0] * terrain.shape[1]
    count, total, square = np.zeros(size), np.zeros(size), np.zeros(size)
    for _, world, _ in placed(fixture, track, stride, max_range):
        cell, valid = terrain.cells(world[:, :2])
        residual = world[valid, 2] - terrain.height(world[valid, :2])
        cell = cell[valid]
        # Ground only: a rock's side is not ground thickness (rock cells are masked anyway).
        keep = np.isfinite(residual) & (np.abs(residual) < 0.25)
        cell, residual = cell[keep], residual[keep]
        count += np.bincount(cell, minlength=size)
        total += np.bincount(cell, weights=residual, minlength=size)
        square += np.bincount(cell, weights=residual ** 2, minlength=size)
    with np.errstate(invalid='ignore', divide='ignore'):
        mean = total / count
        spread = np.sqrt(np.maximum(square / count - mean ** 2, 0.0))
    return (count.reshape(terrain.shape), mean.reshape(terrain.shape),
            spread.reshape(terrain.shape))


def accumulate_layered(fixture, track, terrain, stride, max_range, library):
    """The 0.1 LayeredTerrain: the last measured ground height its window gave each cell."""
    sys.path.insert(0, __file__.rsplit('/', 1)[0])
    from layered_terrain import TerrainMapper
    error = np.full(terrain.shape, np.nan)
    uncertainty = np.full(terrain.shape, np.nan)
    count = np.zeros(terrain.shape)
    width, half = 200, 10.0
    mapper, origin, projected = None, None, 0
    cost_s = 0.0
    for stamp, world, sensor in placed(fixture, track, stride, max_range):
        began = time.process_time()
        snapped = np.round(sensor[:2] / CELL) * CELL - half
        if mapper is None:
            mapper = TerrainMapper(library, width=width, height=width, resolution=CELL,
                                   origin=tuple(snapped))
            origin = snapped
        elif np.abs(snapped - origin).max() > 1.0:
            mapper.shift_origin(*snapped)
            origin = snapped
        mapper.integrate(world, stamp, sensor)
        projected += 1
        if projected % 5:
            cost_s += time.process_time() - began
            continue
        layers = mapper.project(stamp)
        cost_s += time.process_time() - began
        reason, ground = layers[:, :, 1], layers[:, :, 2]
        iy, ix = np.nonzero(reason == 1)   # MEASURED_GROUND
        xy = origin + (np.stack([ix, iy], axis=1) + 0.5) * CELL
        cell, valid = terrain.cells(xy)
        rows, cols = np.unravel_index(cell[valid], terrain.shape)
        error[rows, cols] = ground[iy[valid], ix[valid]] - terrain.height(xy[valid])
        uncertainty[rows, cols] = layers[iy[valid], ix[valid], 3]
        count[rows, cols] += 1
    return count, error, uncertainty, cost_s


def from_groundmap(prefix, terrain):
    """A map of groundmap_replay: its cells put in the world with the map's own frame tie."""
    meta = json.load(open(prefix + '.json'))
    shape = (meta['height'], meta['width'])
    layers = np.fromfile(prefix + '.bin', dtype='<f4').reshape(len(meta['layers']), *shape)
    height, spread_in, weight = layers[0], layers[1], layers[2]
    iy, ix = np.nonzero(np.isfinite(height))
    origin, resolution = meta['origin'], meta['resolution']
    local = np.stack([origin[0] + (ix + 0.5) * resolution, origin[1] + (iy + 0.5) * resolution,
                      height[iy, ix], np.ones(len(ix))], axis=1)
    world = (np.array(meta['world_from_map']).reshape(4, 4) @ local.T).T
    cell, valid = terrain.cells(world[:, :2])
    rows, cols = np.unravel_index(cell[valid], terrain.shape)
    error = np.full(terrain.shape, np.nan)
    spread = np.full(terrain.shape, np.nan)
    count = np.zeros(terrain.shape)
    error[rows, cols] = world[valid, 2] - terrain.height(world[valid, :2])
    spread[rows, cols] = spread_in[iy[valid], ix[valid]]
    count[rows, cols] = weight[iy[valid], ix[valid]]
    return count, error, spread, meta


def local_error(error, known, half=10):
    """error minus its mean over the known cells within `half` cells (a box)."""
    from scipy.ndimage import uniform_filter
    filled = np.where(known, error, 0.0)
    size = 2 * half + 1
    total = uniform_filter(filled, size=size, mode='constant')
    weight = uniform_filter(known.astype(float), size=size, mode='constant')
    with np.errstate(invalid='ignore', divide='ignore'):
        return error - total / weight


def summarise(name, terrain, truth, count, error, spread, radius, min_count):
    """Print and return the metrics over the rock-free cells near the path."""
    path = truth.p[::30, :2]
    centres = terrain.origin + (np.stack(np.meshgrid(
        np.arange(terrain.shape[1]), np.arange(terrain.shape[0])), axis=-1) + 0.5) * CELL
    near = np.zeros(terrain.shape, dtype=bool)
    for p in path:
        near |= ((centres - p) ** 2).sum(axis=-1) < radius ** 2
    eligible = near & ~terrain.rock & np.isfinite(terrain.z)
    known = eligible & (count >= min_count) & (count > 0) & np.isfinite(error)
    e = error[known]
    out = {'method': name, 'eligible_cells': int(eligible.sum()), 'known_cells': int(known.sum()),
           'coverage': float(known.sum() / max(1, eligible.sum()))}
    if len(e):
        out.update(height_bias=float(e.mean()), height_rms=float(np.sqrt((e ** 2).mean())),
                   height_p95=float(np.percentile(np.abs(e), 95)),
                   height_worst=float(np.abs(e).max()))
        local = local_error(error, known)[known]
        out.update(local_rms=float(np.sqrt((local ** 2).mean())),
                   local_p95=float(np.percentile(np.abs(local), 95)),
                   local_worst=float(np.abs(local).max()))
    s = spread[known & np.isfinite(spread)]
    if len(s):
        out.update(thickness_median=float(np.median(s)),
                   thickness_p95=float(np.percentile(s, 95)))
    print(f"{name:28s} cover {out['coverage']:.2f} ({out['known_cells']} cells)  "
          f"height bias {out.get('height_bias', float('nan')) * 1e3:+6.1f} mm  "
          f"rms {out.get('height_rms', float('nan')) * 1e3:5.1f}  "
          f"p95 {out.get('height_p95', float('nan')) * 1e3:5.1f}  "
          f"worst {out.get('height_worst', float('nan')) * 1e3:6.1f}  "
          f"local rms {out.get('local_rms', float('nan')) * 1e3:4.1f} "
          f"p95 {out.get('local_p95', float('nan')) * 1e3:4.1f}   "
          f"thickness median {out.get('thickness_median', float('nan')) * 1e3:5.1f} mm  "
          f"p95 {out.get('thickness_p95', float('nan')) * 1e3:5.1f}")
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('fixture')
    parser.add_argument('sim_dir')
    parser.add_argument('--method', choices=['points', 'layered', 'groundmap'], default='points')
    parser.add_argument('--poses', choices=['truth', 'map', 'odom', 'reference'], default='truth')
    parser.add_argument('--csv', help='lio_replay output (poses map | odom)')
    parser.add_argument('--map', help='groundmap_replay output prefix (method groundmap)')
    parser.add_argument('--library', help='libastrobot_terrain_c.so (method layered)')
    parser.add_argument('--stride', type=int, default=1, help='use every n-th sweep')
    parser.add_argument('--max-range', type=float, default=8.0, help='m from the sensor')
    parser.add_argument('--radius', type=float, default=5.0, help='m around the path (coverage)')
    parser.add_argument('--min-count', type=int, default=1)
    parser.add_argument('--label')
    parser.add_argument('--json')
    args = parser.parse_args()

    fixture = Fixture(args.fixture)
    terrain = Terrain(args.sim_dir)
    if args.method == 'groundmap':
        args.poses = 'truth'    # the map carries its own tie to the world
    track, truth = load_track(fixture, args.poses, args.csv)
    began, extra = time.process_time(), {}
    if args.method == 'points':
        count, error, spread = accumulate_points(
            fixture, track, terrain, args.stride, args.max_range)
        min_count = max(args.min_count, 20)
    elif args.method == 'layered':
        count, error, spread, cost_s = accumulate_layered(
            fixture, track, terrain, args.stride, args.max_range, args.library)
        min_count = args.min_count
        extra['layered_cpu_s'] = cost_s
    else:
        count, error, spread, meta = from_groundmap(args.map, terrain)
        min_count = 0
        extra.update({k: meta[k] for k in meta if k not in (
            'origin', 'width', 'height', 'layers', 'world_from_map', 'resolution')})
    name = args.label or (f'groundmap/{meta["poses"]}' if args.method == 'groundmap'
                          else f'{args.method}/{args.poses}')
    out = summarise(name, terrain, truth, count, error, spread, args.radius, min_count)
    out.update(extra, cpu_s=time.process_time() - began, sweeps=len(fixture.sweep_offsets),
               fixture=args.fixture)
    if args.json:
        with open(args.json, 'a') as f:
            f.write(json.dumps(out) + '\n')


if __name__ == '__main__':
    main()
