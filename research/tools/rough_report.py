#!/usr/bin/env python3
"""
A drive on a rough world (small rocks under the wheels), against the simulator's ground truth.

  motion     roll and pitch of the rover (ground truth) and how fast they change
  crossings  rocks that passed under a wheel or under the chassis, by how far they stand above
             the ground, with the tilt of the rover while it was on them
  slam       position, height and tilt error of astrobot_lio (map and odometry poses), over the
             whole drive and within 2 s of a wheel on a rock

  rough_report.py <fixture.alf> <lio_replay.csv> <sim dir> [--json out.json] [--series out.npz]

The series file holds the time series (for plots and the video).
"""
import argparse
import json

import numpy as np
from scipy.spatial.transform import Rotation

from terrain_score import Fixture, Terrain, load_track

# Husky: wheel centres in the base frame and the contact patch half sizes (m).
WHEELS = np.array([[0.256, 0.285], [0.256, -0.285], [-0.256, 0.285], [-0.256, -0.285]])
WHEEL_HALF = np.array([0.08, 0.06])
BODY_HALF = np.array([0.495, 0.335])
BINS = [(0.0, 0.03), (0.03, 0.05), (0.05, 0.08), (0.08, 0.12), (0.12, 0.20), (0.20, 9.0)]


def tilt_of(rotation):
    """(roll, pitch) in degrees of 3x3 rotations (N,3,3)."""
    e = Rotation.from_matrix(rotation).as_euler('zyx', degrees=True)
    return e[:, 2], e[:, 1]


def up_angle(a, b):
    """Angle in degrees between the up axes of two sets of rotations."""
    c = np.einsum('ni,ni->n', a[:, :, 2], b[:, :, 2])
    return np.degrees(np.arccos(np.clip(c, -1.0, 1.0)))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('fixture')
    parser.add_argument('csv')
    parser.add_argument('sim_dir')
    parser.add_argument('--json')
    parser.add_argument('--series')
    args = parser.parse_args()
    fixture = Fixture(args.fixture)
    terrain = Terrain(args.sim_dir)
    scene = json.load(open(f'{args.sim_dir}/natural_scene.json'))
    map_track, truth = load_track(fixture, 'map', args.csv)
    odom_track, _ = load_track(fixture, 'odom', args.csv)

    t = map_track.t
    gt = truth.at(t)
    est = {'map': map_track.at(t), 'odom': odom_track.at(t)}
    roll, pitch = tilt_of(gt[:, :3, :3])
    step = np.diff(gt[:, :3, 3], axis=0)
    distance = float(np.linalg.norm(step[:, :2], axis=1).sum())
    dt = np.diff(t)
    rate = np.hypot(np.diff(roll), np.diff(pitch)) / np.maximum(dt, 1e-3)
    moving = np.concatenate([[False], np.linalg.norm(step[:, :2], axis=1) / np.maximum(dt, 1e-3) > 0.02])

    # What a rock adds to the tilt: the tilt minus its own median over 6 s (the slope the rover is on).
    from scipy.ndimage import median_filter
    width = max(3, int(6.0 / max(np.median(dt), 1e-3)) | 1)
    ground_roll, ground_pitch = median_filter(roll, width, mode='nearest'), median_filter(pitch, width, mode='nearest')
    excess = np.hypot(roll - ground_roll, pitch - ground_pitch)

    print(f'drive: {t[-1] - t[0]:.0f} s, {distance:.1f} m, moving {100 * moving.mean():.0f} % of the time')
    print('  roll  p50 |%.1f|  p95 %.1f  max %.1f deg;  pitch p50 |%.1f|  p95 %.1f  max %.1f deg' % (
        *np.percentile(np.abs(roll), [50, 95, 100]), *np.percentile(np.abs(pitch), [50, 95, 100])))
    print('  tilt away from its 6 s median (bumps): p95 %.1f  p99 %.1f  max %.1f deg; '
          'tilt rate p99 %.1f  max %.1f deg/s' % (
              *np.percentile(excess, [95, 99, 100]), *np.percentile(rate, [99, 100])))

    # Rocks under a wheel or under the chassis.
    base_from_world = np.linalg.inv(gt)
    on_rock = np.zeros(len(t), dtype=bool)
    crossings = []
    for obj in scene['objects']:
        lo, hi = np.array(obj['minimum']), np.array(obj['maximum'])
        centre = (lo[:2] + hi[:2]) / 2
        half = (hi[:2] - lo[:2]) / 2
        near = np.linalg.norm(gt[:, :2, 3] - centre, axis=1) < 1.2 + np.linalg.norm(half)
        if not near.any():
            continue
        idx = np.nonzero(near)[0]
        local = np.einsum('nij,j->ni', base_from_world[idx][:, :2, :2], centre) + \
            base_from_world[idx][:, :2, 3]
        reach = np.linalg.norm(half) * 0.7        # the box drawn as a disc of about its size
        wheel = (np.abs(local[:, None, :] - WHEELS[None]) < WHEEL_HALF + reach).all(axis=2).any(axis=1)
        body = (np.abs(local) < BODY_HALF + reach).all(axis=1)
        if not body.any():
            continue
        proud = float(hi[2] - terrain.height(centre[None])[0])
        on_rock[idx[wheel]] = True
        span = idx[body]
        crossings.append(dict(
            proud=proud, wheel=bool(wheel.any()), t=float(t[span[0]]),
            xy=centre.tolist(), width=float(2 * half.max()),
            excess=float(excess[span].max()), rate=float(rate[np.clip(span, 0, len(rate) - 1)].max())))
    print(f'crossings: {len(crossings)} rocks passed under the rover, '
          f"{sum(c['wheel'] for c in crossings)} under a wheel")
    print('  standing (m)   under chassis   under a wheel   bump in tilt while on it: median / max deg')
    table = []
    for a, b in BINS:
        inside = [c for c in crossings if a <= c['proud'] < b]
        wheel = [c for c in inside if c['wheel']]
        ex = [c['excess'] for c in wheel]
        table.append(dict(bin=[a, b], chassis=len(inside), wheel=len(wheel),
                          excess_median=float(np.median(ex)) if ex else None,
                          excess_max=float(np.max(ex)) if ex else None))
        label = f'{a:.2f}-{b:.2f}' if b < 9 else f'>{a:.2f}'
        print(f'  {label:>12}   {len(inside):8d}   {len(wheel):12d}        ' +
              (f'{np.median(ex):.1f} / {np.max(ex):.1f}' if ex else '-'))

    # SLAM against ground truth.
    window = np.zeros(len(t), dtype=bool)
    for i in np.nonzero(on_rock)[0]:
        window |= np.abs(t - t[i]) < 2.0
    out = dict(duration=float(t[-1] - t[0]), distance=distance, crossings=crossings, bins=table,
               roll_max=float(np.abs(roll).max()), pitch_max=float(np.abs(pitch).max()),
               excess_max=float(excess.max()), slam={})
    series = dict(t=t, roll=roll, pitch=pitch, excess=excess, on_rock=on_rock,
                  gt_xyz=gt[:, :3, 3], ground_roll=ground_roll, ground_pitch=ground_pitch)
    print('slam (astrobot_lio against ground truth):')
    for name, poses in est.items():
        d = poses[:, :3, 3] - gt[:, :3, 3]
        horizontal = np.linalg.norm(d[:, :2], axis=1)
        tilt = up_angle(poses[:, :3, :3], gt[:, :3, :3])
        yaw = np.degrees(np.arctan2(poses[:, 1, 0], poses[:, 0, 0]) - np.arctan2(gt[:, 1, 0], gt[:, 0, 0]))
        yaw = (yaw + 180.0) % 360.0 - 180.0
        row = dict(horizontal_rms=float(np.sqrt((horizontal ** 2).mean())), horizontal_max=float(horizontal.max()),
                   end=float(horizontal[-1]), height_max=float(np.abs(d[:, 2]).max()),
                   tilt_p95=float(np.percentile(tilt, 95)), tilt_max=float(tilt.max()),
                   yaw_max=float(np.abs(yaw).max()),
                   on_rock_horizontal_max=float(horizontal[window].max()) if window.any() else None,
                   on_rock_tilt_max=float(tilt[window].max()) if window.any() else None)
        out['slam'][name] = row
        series[f'{name}_xyz'] = poses[:, :3, 3]
        series[f'{name}_error'] = horizontal
        series[f'{name}_tilt_error'] = tilt
        print(f'  {name:>4}: horizontal rms {row["horizontal_rms"]:.3f}  max {row["horizontal_max"]:.3f}  '
              f'end {row["end"]:.3f} m ({100 * row["end"] / max(distance, 1e-6):.2f} % of {distance:.0f} m); '
              f'height max {row["height_max"]:.3f} m; tilt error p95 {row["tilt_p95"]:.2f}  '
              f'max {row["tilt_max"]:.2f} deg; yaw max {row["yaw_max"]:.2f} deg')
        if window.any():
            print(f'        within 2 s of a wheel on a rock ({100 * window.mean():.0f} % of the drive): '
                  f'horizontal max {row["on_rock_horizontal_max"]:.3f} m, tilt error max {row["on_rock_tilt_max"]:.2f} deg')
    rows = np.atleast_2d(np.loadtxt(args.csv, delimiter=','))
    out['closures'] = [int(rows[-1, 19]), int(rows[-1, 20])]
    out['health_not_ok'] = float((rows[:, 1] != rows[0, 1]).mean())
    out['epochs'] = int(rows[:, 2].max() - rows[:, 2].min() + 1)
    print(f"  closures {out['closures'][0]} accepted, {out['closures'][1]} rejected; epochs {out['epochs']}; "
          f"health other than the first sweep's on {100 * out['health_not_ok']:.1f} % of sweeps")
    if args.json:
        json.dump(out, open(args.json, 'w'), indent=1)
    if args.series:
        np.savez_compressed(args.series, **series)


if __name__ == '__main__':
    main()
