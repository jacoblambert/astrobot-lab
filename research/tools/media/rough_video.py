#!/usr/bin/env python3
"""
Four-view video of a rough-world drive: the simulator's two cameras, the registered LiDAR points
accumulated on the SLAM's poses, and the live ground map around the rover (bird's-eye view) with
the simulator's rocks drawn over it.

  rough_video.py <run dir> <out.mp4> [--speed 6] [--fps 20] [--start s] [--end s]

Needs <run>/viz (rough_extract.py), <run>/sim (scene), <run>/sim/demo_cams (camera frames).
Everything is drawn in the estimator's odometry frame; ground truth (rocks, true path) is brought
into it with the first pose. The map calls a cell an obstacle from 4 cm above the ground (amber, red from 10 cm). Each
simulator rock in view is ringed: green = caught, magenta = a rock of 5 cm or more that was seen
and not caught, grey = under 5 cm. Cyan cells are obstacles with no rock within 0.25 m.
"""
import argparse
import json
import os
import subprocess

import cv2
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

LOW, HIGH = 0.04, 0.10      # map: obstacle from LOW (m above the ground), tall from HIGH
EXPECT = 0.05               # a simulator rock standing this much should be caught
MARGIN = 0.25               # m around a rock's box that still counts as the rock
W, H = 1920, 1080
GREY, AMBER, RED = (150, 150, 150), (40, 170, 250), (60, 60, 235)        # BGR
FALSE, CAUGHT, MISSED, SMALL = (255, 255, 0), (90, 235, 90), (255, 60, 255), (120, 120, 120)
FONT = cv2.FONT_HERSHEY_SIMPLEX


def matrix(p):
    m = np.eye(4)
    m[:3, :3] = Rotation.from_quat(p[3:7]).as_matrix()
    m[:3, 3] = p[:3]
    return m


def text(img, s, xy, scale=0.55, colour=(235, 235, 235), thick=1):
    cv2.putText(img, s, xy, FONT, scale, (0, 0, 0), thick + 2, cv2.LINE_AA)
    cv2.putText(img, s, xy, FONT, scale, colour, thick, cv2.LINE_AA)


class Cams:
    def __init__(self, folder):
        self.folder = folder
        rows = [json.loads(line) for line in open(os.path.join(folder, 'frames.jsonl'))]
        self.t = np.array([r['t'] for r in rows])
        self.n = [r['n'] for r in rows]

    def at(self, t, size):
        i = int(np.clip(np.searchsorted(self.t, t), 0, len(self.t) - 1))
        img = cv2.imread(os.path.join(self.folder, f'{self.n[i]:06d}.jpg'))
        if img is None:
            return np.zeros((size[1], size[0], 3), np.uint8)
        # Tone for the video: the gravel ground renders dark (0.6 lifts its shadows); the
        # regolith ground is bright (VIDEO_GAMMA=1.2 holds its highlights).
        img = (255.0 * (img / 255.0) ** float(os.getenv('VIDEO_GAMMA', '0.6'))).astype(np.uint8)
        return cv2.resize(img, size, interpolation=cv2.INTER_AREA)


def classes(ground, relief, hill):
    """BGR image of one grid: ground shaded, amber and red by relief, unknown dark."""
    known = np.isfinite(ground)
    shade = np.clip(0.55 + 0.45 * hill, 0.25, 1.0)[..., None]
    img = (np.array(GREY)[None, None] * shade).astype(np.uint8)
    img[known & (relief >= LOW)] = AMBER
    img[known & (relief >= HIGH)] = RED
    img[~known] = (22, 18, 16)
    return img


def hillshade(ground, resolution):
    g = np.where(np.isfinite(ground), ground, np.nan)
    gy, gx = np.gradient(g, resolution)
    s = -(gx * 0.6 + gy * 0.6)
    return np.nan_to_num(np.clip(s * 2.5, -1, 1))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('run')
    parser.add_argument('out')
    parser.add_argument('--speed', type=float, default=6.0)
    parser.add_argument('--fps', type=int, default=20)
    parser.add_argument('--start', type=float)
    parser.add_argument('--end', type=float)
    parser.add_argument('--title', default='Rough world: SLAM and ground map while driving over small rocks')
    args = parser.parse_args()
    viz = os.path.join(args.run, 'viz')
    truth = np.load(os.path.join(viz, 'truth.npy'))
    sweeps = np.load(os.path.join(viz, 'sweeps.npz'))
    grids = np.load(os.path.join(viz, 'grids.npz'))
    scene = json.load(open(os.path.join(args.run, 'sim', 'natural_scene.json')))
    tile = np.load(os.path.join(args.run, 'sim', 'clearance_tile.npz'))
    cams = {name: Cams(os.path.join(args.run, 'sim', 'demo_cams', name)) for name in ('chase', 'side')}
    events = []
    if os.path.exists(os.path.join(args.run, 'drive.jsonl')):
        events = [json.loads(line) for line in open(os.path.join(args.run, 'drive.jsonl'))]

    # Tracks. The odometry frame is tied to the world with the first registered pose.
    st, sp = sweeps['t'], sweeps['pose']
    truth_slerp = Slerp(truth[:, 0], Rotation.from_quat(truth[:, 4:8]))

    def truth_at(t):
        t = np.clip(t, truth[0, 0], truth[-1, 0])
        m = np.eye(4)
        m[:3, :3] = truth_slerp(t).as_matrix()
        m[:3, 3] = [np.interp(t, truth[:, 0], truth[:, 1 + c]) for c in range(3)]
        return m

    world_from_odom = truth_at(st[0]) @ np.linalg.inv(matrix(sp[0]))
    odom_from_world = np.linalg.inv(world_from_odom)
    est_xyz = sp[:, :3]
    est_yaw = Rotation.from_quat(sp[:, 3:7]).as_euler('zyx')[:, 0]
    gt_in_odom = (odom_from_world[:3, :3] @ np.stack(
        [np.interp(st, truth[:, 0], truth[:, 1 + c]) for c in range(3)]) + odom_from_world[:3, 3:4]).T
    error = np.linalg.norm((est_xyz - gt_in_odom)[:, :2], axis=1)
    gt_euler = truth_slerp(np.clip(st, truth[0, 0], truth[-1, 0])).as_euler('zyx', degrees=True)
    roll, pitch = gt_euler[:, 2], gt_euler[:, 1]
    travelled = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(gt_in_odom[:, :2], axis=0), axis=1))])

    # Rocks in the odometry frame, with how far each stands above the simulator's terrain.
    from scipy.spatial import cKDTree
    tree = cKDTree(tile['xy'])
    rocks = []
    for obj in scene['objects']:
        lo, hi = np.array(obj['minimum']), np.array(obj['maximum'])
        c = (lo[:2] + hi[:2]) / 2
        proud = hi[2] - tile['z'][tree.query(c)[1]]
        p = odom_from_world @ np.array([c[0], c[1], hi[2], 1.0])
        rocks.append((p[0], p[1], float((hi[:2] - lo[:2]).max() / 2), float(proud)))
    rocks = np.array(rocks)

    # Points: one per 4 cm voxel, in order of arrival.
    points = sweeps['points']
    owner = np.repeat(np.arange(len(st)), sweeps['count'])
    key = np.floor(points / 0.04).astype(np.int64)
    key = (key[:, 0] + 100000) + (key[:, 1] + 100000) * 200000 + (key[:, 2] + 5000) * 200000 * 200000
    _, first = np.unique(key, return_index=True)
    first.sort()
    points, point_t = points[first], st[owner[first]]
    print(f'{len(points)} points after thinning, {len(grids["t"])} grids, {len(st)} poses')

    # A ground mosaic (last value seen) to colour the points by their height above the ground.
    gh, gw, res = int(grids['shape'][0]), int(grids['shape'][1]), float(grids['shape'][2])
    lo = np.floor(points[:, :2].min(axis=0)) - 12
    size = np.ceil((points[:, :2].max(axis=0) + 12 - lo) / res).astype(int)
    mosaic = np.full((size[1], size[0]), np.nan, np.float32)
    for k in range(len(grids['t'])):
        g = grids['ground'][k].astype(np.float32).reshape(gh, gw)
        c0 = np.round((grids['origin'][k] - lo) / res).astype(int)
        view = mosaic[c0[1]:c0[1] + gh, c0[0]:c0[0] + gw]
        if view.shape == g.shape:
            np.copyto(view, g, where=np.isfinite(g))
    cell = np.floor((points[:, :2] - lo) / res).astype(int)
    ground = mosaic[np.clip(cell[:, 1], 0, size[1] - 1), np.clip(cell[:, 0], 0, size[0] - 1)]
    above = np.where(np.isfinite(ground), points[:, 2] - ground, 0.0)
    shade = np.clip(0.55 + 2.0 * (points[:, 2] - np.nanmedian(points[:, 2])), 0.35, 1.0)[:, None]
    colour = (np.array(GREY, np.float32)[None] * shade)
    colour[above >= LOW] = AMBER
    colour[above >= HIGH] = RED
    colour = colour.astype(np.uint8)

    t0 = args.start if args.start is not None else st[0]
    t1 = args.end if args.end is not None else st[-1]
    step = args.speed / args.fps
    times = np.arange(t0, t1, step)
    ff = subprocess.Popen(
        ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-s', f'{W}x{H}',
         '-r', str(args.fps), '-i', '-', '-c:v', 'libx264', '-preset', 'medium', '-crf', '21',
         '-pix_fmt', 'yuv420p', args.out], stdin=subprocess.PIPE)

    heading = None
    PW, PH = 960, 540
    focal = 0.5 * PW / np.tan(np.radians(32))
    for index, t in enumerate(times):
        i = int(np.clip(np.searchsorted(st, t), 0, len(st) - 1))
        pos, yaw = est_xyz[i], est_yaw[i]
        frame = np.zeros((H, W, 3), np.uint8)
        frame[:540, :960] = cams['chase'].at(t, (960, 540))
        frame[:540, 960:] = cams['side'].at(t, (960, 540))

        # Point view: a camera behind the rover, turning slowly with it.
        h = np.array([np.cos(yaw), np.sin(yaw)])
        heading = h if heading is None else heading + 0.06 * (h - heading)
        heading = heading / np.linalg.norm(heading)
        eye = pos + np.array([-5.5 * heading[0], -5.5 * heading[1], 3.4])
        look = pos + np.array([1.5 * heading[0], 1.5 * heading[1], 0.0])
        fwd = (look - eye) / np.linalg.norm(look - eye)
        right = np.cross(fwd, [0, 0, 1.0])
        right /= np.linalg.norm(right)
        up = np.cross(right, fwd)
        view = np.stack([right, -up, fwd])

        def project(p):
            c = (p - eye) @ view.T
            z = np.maximum(c[:, 2], 1e-6)
            return np.stack([PW / 2 + focal * c[:, 0] / z, PH / 2 + focal * c[:, 1] / z], axis=1), c[:, 2]

        panel = np.full((PH, PW, 3), (14, 12, 10), np.uint8)
        n = int(np.searchsorted(point_t, t, side='right'))
        near = np.nonzero(np.abs(points[:n, :2] - pos[:2]).max(axis=1) < 18.0)[0]
        uv, depth = project(points[near])
        ok = (depth > 0.3) & (uv[:, 0] >= 1) & (uv[:, 0] < PW - 1) & (uv[:, 1] >= 1) & (uv[:, 1] < PH - 1)
        near, uv, depth = near[ok], uv[ok].astype(int), depth[ok]
        order = np.argsort(-depth)
        u, v, c = uv[order, 0], uv[order, 1], colour[near[order]]
        fade = np.clip(1.25 - depth[order] / 22.0, 0.35, 1.0)[:, None]
        c = (c * fade).astype(np.uint8)
        for du in (0, 1):
            for dv in (0, 1):
                panel[v + dv, u + du] = c
        # The rover: a box on the estimator's pose, and its trail.
        rot = Rotation.from_quat(sp[i, 3:7]).as_matrix()
        corners = np.array([[x, y, z] for x in (-0.495, 0.495) for y in (-0.335, 0.335) for z in (0.05, 0.40)])
        cu, cd = project(corners @ rot.T + pos)
        if (cd > 0.3).all():
            for a, b in [(0, 1), (2, 3), (4, 5), (6, 7), (0, 2), (1, 3), (4, 6), (5, 7), (0, 4), (1, 5), (2, 6), (3, 7)]:
                cv2.line(panel, tuple(cu[a].astype(int)), tuple(cu[b].astype(int)), (90, 230, 120), 2, cv2.LINE_AA)
        trail = est_xyz[max(0, i - 3000):i + 1:10] + [0, 0, 0.03]
        if len(trail) > 1:
            tu, td = project(trail)
            keep = td > 0.3
            pts = tu[keep].astype(np.int32)
            if len(pts) > 1:
                cv2.polylines(panel, [pts], False, (90, 230, 120), 1, cv2.LINE_AA)
        text(panel, 'LiDAR points on the SLAM poses (astrobot_lio, no ground truth)', (14, 26))
        text(panel, f'{n / 1e6:.2f} M points', (14, 50), 0.5, (190, 190, 190))
        frame[540:, :960] = panel

        # Bird's-eye view: the live ground map window.
        k = int(np.clip(np.searchsorted(grids['t'], t, side='right') - 1, 0, len(grids['t']) - 1))
        g = grids['ground'][k].astype(np.float32).reshape(gh, gw)
        r = grids['relief'][k].astype(np.float32).reshape(gh, gw)
        bev = classes(g, r, hillshade(g, res))
        scale = 540.0 / (gw * res)
        bev = cv2.resize(bev[::-1], (540, 540), interpolation=cv2.INTER_NEAREST)
        origin = grids['origin'][k]

        def pix(xy):
            xy = np.atleast_2d(xy)
            return np.stack([(xy[:, 0] - origin[0]) * scale, 540 - (xy[:, 1] - origin[1]) * scale], axis=1)

        inside = (np.abs(rocks[:, 0] - origin[0] - gw * res / 2) < gw * res / 2) & \
            (np.abs(rocks[:, 1] - origin[1] - gh * res / 2) < gh * res / 2)
        known = np.isfinite(g)
        obstacle = known & (r >= LOW)
        near_rock = np.zeros((gh, gw), bool)
        tally = dict(caught=0, missed=0)
        rings = []
        for x, y, radius, proud in rocks[inside]:
            c0 = np.floor((np.array([x - radius, y - radius]) - origin) / res).astype(int)
            c1 = np.ceil((np.array([x + radius, y + radius]) - origin) / res).astype(int)
            m = int(np.ceil(MARGIN / res))
            near_rock[max(c0[1] - m, 0):c1[1] + m, max(c0[0] - m, 0):c1[0] + m] = True
            box = (slice(max(c0[1] - 1, 0), c1[1] + 1), slice(max(c0[0] - 1, 0), c1[0] + 1))
            if known[box].size == 0 or known[box].mean() < 0.5:
                continue                      # not seen yet
            flagged = bool(obstacle[box].any())
            if proud >= EXPECT:
                tally['caught' if flagged else 'missed'] += 1
                rings.append((x, y, radius, CAUGHT if flagged else MISSED, 2))
            else:
                rings.append((x, y, radius, CAUGHT if flagged else SMALL, 1))
        false = obstacle & ~near_rock
        up = cv2.resize(false[::-1].astype(np.uint8), (540, 540), interpolation=cv2.INTER_NEAREST) > 0
        bev[up] = FALSE
        for x, y, radius, col, thick in rings:
            p = pix([x, y])[0].astype(int)
            cv2.circle(bev, tuple(p), max(4, int(radius * scale) + 3), col, thick, cv2.LINE_AA)
        trail = pix(est_xyz[max(0, i - 6000):i + 1:10, :2]).astype(np.int32)
        if len(trail) > 1:
            cv2.polylines(bev, [trail], False, (90, 230, 120), 1, cv2.LINE_AA)
        body = np.array([[0.495, 0.335], [0.495, -0.335], [-0.495, -0.335], [-0.495, 0.335]])
        r2 = np.array([[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]])
        cv2.polylines(bev, [pix(body @ r2.T + pos[:2]).astype(np.int32)], True, (90, 230, 120), 2, cv2.LINE_AA)
        nose = pix(np.array([[0.495, 0.0], [0.9, 0.0]]) @ r2.T + pos[:2]).astype(int)
        cv2.line(bev, tuple(nose[0]), tuple(nose[1]), (90, 230, 120), 2, cv2.LINE_AA)
        text(bev, 'Ground map, 20 m window (live)', (10, 24))
        frame[540:, 960:1500] = bev

        # Numbers and plots.
        side = np.full((540, 420, 3), (24, 22, 20), np.uint8)
        crossed = sum(1 for e in events if e.get('event') == 'crossed' and e['t'] <= t)
        stuck = sum(1 for e in events if e.get('event') == 'stuck' and e['t'] <= t)
        rows = [
            (f't = {t - st[0]:6.0f} s   x{args.speed:g}', (235, 235, 235)),
            (f'driven {travelled[i]:6.1f} m', (235, 235, 235)),
            (f'rocks put under a wheel: {crossed}' + (f'   stuck: {stuck}' if stuck else ''), (235, 235, 235)),
            (f'roll {roll[i]:+5.1f}  pitch {pitch[i]:+5.1f} deg (truth)', (235, 235, 235)),
            (f'SLAM position error {100 * error[i]:5.1f} cm', (90, 230, 120)),
            (f'in view: {tally["caught"]} caught, {tally["missed"]} missed, {int(false.sum())} false cells', (235, 235, 235)),
        ]
        for j, (s, col) in enumerate(rows):
            text(side, s, (14, 30 + 26 * j), 0.55, col)
        legend = [('ground', GREY, -1), (f'obstacle: {100 * LOW:.0f}-{100 * HIGH:.0f} cm above ground', AMBER, -1),
                  (f'obstacle: {100 * HIGH:.0f} cm and more', RED, -1),
                  ('false alarm: obstacle with no rock there', FALSE, -1),
                  (f'rock of {100 * EXPECT:.0f} cm+ caught', CAUGHT, 2), (f'rock of {100 * EXPECT:.0f} cm+ missed', MISSED, 2),
                  (f'rock under {100 * EXPECT:.0f} cm (not expected)', SMALL, 1)]
        for j, (label, col, fill) in enumerate(legend):
            if fill < 0:
                cv2.rectangle(side, (14, 190 + 20 * j), (28, 202 + 20 * j), col, -1)
            else:
                cv2.circle(side, (21, 196 + 20 * j), 7, col, fill, cv2.LINE_AA)
            text(side, label, (40, 201 + 20 * j), 0.43)

        def plot(y0, series, colours, label, span, lo_v, hi_v):
            cv2.rectangle(side, (14, y0), (406, y0 + 90), (60, 56, 52), 1)
            text(side, label, (18, y0 + 16), 0.42, (190, 190, 190))
            a = int(np.searchsorted(st, t - span))
            idx = np.arange(a, i + 1, max(1, (i + 1 - a) // 380))
            if len(idx) < 2:
                return
            x = 14 + 392 * (st[idx] - (t - span)) / span
            for s, col in zip(series, colours):
                y = y0 + 90 - 90 * (np.clip(s[idx], lo_v, hi_v) - lo_v) / (hi_v - lo_v)
                cv2.polylines(side, [np.stack([x, y], axis=1).astype(np.int32)], False, col, 1, cv2.LINE_AA)

        plot(336, [roll, pitch], [(250, 200, 90), (90, 200, 250)], 'roll (blue) and pitch (orange), last 60 s, +-12 deg', 60.0, -12, 12)
        total = max(t - st[0], 1.0)
        plot(444, [100 * error], [(90, 230, 120)], 'SLAM position error since the start, 0-10 cm', total, 0, 10)
        frame[540:, 1500:] = side
        text(frame, 'Simulator: chase camera', (14, 26))
        text(frame, 'Simulator: side camera', (974, 26))
        text(frame, args.title, (14, 530), 0.6)
        ff.stdin.write(frame.tobytes())
        if index % 200 == 0:
            print(f'frame {index}/{len(times)}', flush=True)
    ff.stdin.close()
    ff.wait()
    print('wrote', args.out)


if __name__ == '__main__':
    main()
