#!/usr/bin/env python3
"""
Video of a mission driven by the core navigation: the simulator's two cameras, the live cost map
around the rover with the path being followed, and the cost map of everything seen so far.

  nav_video.py <run dir> <out.mp4> [--speed 8] [--fps 20] [--start s] [--end s]

Needs <run>/viz (rough_extract.py on the run's bag), <run>/sim (scene, demo_cams). Drawn in the
estimator's odometry frame; simulator rocks are brought into it with the first pose. Cost: grey
free, yellow to orange costly (1..90), lethal by reason (red step, purple slope, blue drop or
flank), dark unknown. Rings are simulator rocks: white = under the lethal height (crossable or
ignorable), green = lethal height and lethal in the map, magenta = lethal height, seen, not lethal.
"""
import argparse
import json
import os
import subprocess

import cv2
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp

from rough_video import Cams, hillshade, matrix, text

W, H = 1920, 1080
LETHAL_HEIGHT = 0.07
STEP, SLOPE, DROP, UNKNOWN = (60, 60, 235), (200, 70, 170), (230, 140, 40), (22, 18, 16)   # BGR
GREEN, MAGENTA, WHITE, PATH = (90, 235, 90), (255, 60, 255), (225, 225, 225), (255, 230, 60)
BODY = np.array([[0.495, 0.335], [0.495, -0.335], [-0.495, -0.335], [-0.495, 0.335]])


def paint(ground, cost, reason, res):
    """BGR image of a cost grid (row 0 = lowest y)."""
    shade = np.clip(0.55 + 0.45 * hillshade(ground, res), 0.25, 1.0)[..., None]
    img = np.array((150, 150, 150))[None, None] * shade
    c = np.clip(cost.astype(np.float32) / 90.0, 0, 1)[..., None]
    costly = (1 - c) * np.array((90, 225, 245)) + c * np.array((20, 120, 250))
    mask = (cost > 0) & (cost < 100)
    img[mask] = costly[mask]
    lethal = cost == 100
    img[lethal] = STEP
    img[lethal & (reason == 4)] = SLOPE
    img[lethal & (reason >= 5)] = DROP
    img[cost == 255] = UNKNOWN
    return img.astype(np.uint8)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('run')
    parser.add_argument('out')
    parser.add_argument('--speed', type=float, default=8.0)
    parser.add_argument('--fps', type=int, default=20)
    parser.add_argument('--start', type=float)
    parser.add_argument('--end', type=float)
    parser.add_argument('--title', default='Rough world: SLAM, cost map, planner and tracker (all core packages)')
    args = parser.parse_args()
    viz = os.path.join(args.run, 'viz')
    truth = np.load(os.path.join(viz, 'truth.npy'))
    sweeps = np.load(os.path.join(viz, 'sweeps.npz'))
    grids = np.load(os.path.join(viz, 'grids.npz'))
    nav = np.load(os.path.join(viz, 'nav.npz'))
    scene = json.load(open(os.path.join(args.run, 'sim', 'natural_scene.json')))
    tile = np.load(os.path.join(args.run, 'sim', 'clearance_tile.npz'))
    cams = {name: Cams(os.path.join(args.run, 'sim', 'demo_cams', name)) for name in ('chase', 'side')}

    st, sp = sweeps['t'], sweeps['pose']
    truth_slerp = Slerp(truth[:, 0], Rotation.from_quat(truth[:, 4:8]))

    def truth_at(t):
        t = np.clip(t, truth[0, 0], truth[-1, 0])
        m = np.eye(4)
        m[:3, :3] = truth_slerp(t).as_matrix()
        m[:3, 3] = [np.interp(t, truth[:, 0], truth[:, 1 + c]) for c in range(3)]
        return m

    odom_from_world = matrix(sp[0]) @ np.linalg.inv(truth_at(st[0]))
    est_xy = sp[:, :2]
    est_yaw = Rotation.from_quat(sp[:, 3:7]).as_euler('zyx')[:, 0]
    gt_in_odom = (odom_from_world[:3, :3] @ np.stack(
        [np.interp(st, truth[:, 0], truth[:, 1 + c]) for c in range(3)]) + odom_from_world[:3, 3:4]).T
    error = np.linalg.norm(est_xy - gt_in_odom[:, :2], axis=1)
    euler = truth_slerp(np.clip(st, truth[0, 0], truth[-1, 0])).as_euler('zyx', degrees=True)
    tilt = np.hypot(euler[:, 2], euler[:, 1])
    travelled = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(gt_in_odom[:, :2], axis=0), axis=1))])

    tree = cKDTree(tile['xy'])
    rocks = []
    for obj in scene['objects']:
        lo, hi = np.array(obj['minimum']), np.array(obj['maximum'])
        c = (lo[:2] + hi[:2]) / 2
        proud = hi[2] - tile['z'][tree.query(c)[1]]
        p = odom_from_world @ np.array([c[0], c[1], hi[2], 1.0])
        rocks.append((p[0], p[1], float((hi[:2] - lo[:2]).max() / 2), float(proud)))
    rocks = np.array(rocks)

    # Paths arrive in the map frame: bring each into the odometry frame of its own time.
    corr = nav['corrections']
    paths, a = [], 0
    for t, n in zip(nav['path_t'], nav['path_n']):
        xy = nav['path_xy'][a:a + n].astype(np.float64)
        a += n
        k = int(np.searchsorted(corr[:, 0], t, side='right')) - 1
        if k >= 0 and n:
            m = np.linalg.inv(matrix(corr[k, 1:]))
            xy = xy @ m[:2, :2].T + m[:2, 3]
        paths.append(xy)
    path_t = nav['path_t']

    gh, gw, res = int(grids['shape'][0]), int(grids['shape'][1]), float(grids['shape'][2])
    gt = grids['t']
    lo = np.floor(grids['origin'].min(axis=0)) - 1
    size = np.ceil((grids['origin'].max(axis=0) + [gw * res, gh * res] + 1 - lo) / res).astype(int)
    mos_ground = np.full((size[1], size[0]), np.nan, np.float32)
    mos_cost = np.full((size[1], size[0]), 255, np.uint8)
    mos_reason = np.zeros((size[1], size[0]), np.uint8)
    pasted = -1
    side_px = 540
    mos_scale = side_px / (max(size) * res)

    t0 = args.start if args.start is not None else st[0]
    t1 = args.end if args.end is not None else st[-1]
    times = np.arange(t0, t1, args.speed / args.fps)
    ff = subprocess.Popen(
        ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-s', f'{W}x{H}',
         '-r', str(args.fps), '-i', '-', '-c:v', 'libx264', '-preset', 'medium', '-crf', '21',
         '-pix_fmt', 'yuv420p', args.out], stdin=subprocess.PIPE)
    goals = 0
    for index, t in enumerate(times):
        i = int(np.clip(np.searchsorted(st, t), 0, len(st) - 1))
        pos, yaw = est_xy[i], est_yaw[i]
        r2 = np.array([[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]])
        frame = np.zeros((H, W, 3), np.uint8)
        frame[:540, :960] = cams['chase'].at(t, (960, 540))
        frame[:540, 960:] = cams['side'].at(t, (960, 540))
        k = int(np.clip(np.searchsorted(gt, t, side='right') - 1, 0, len(gt) - 1))
        while pasted < k:
            pasted += 1
            c0 = np.round((grids['origin'][pasted] - lo) / res).astype(int)
            sl = (slice(c0[1], c0[1] + gh), slice(c0[0], c0[0] + gw))
            cost = grids['cost'][pasted].reshape(gh, gw)
            seen = cost != 255
            np.copyto(mos_cost[sl], cost, where=seen)
            np.copyto(mos_reason[sl], grids['reason'][pasted].reshape(gh, gw), where=seen)
            np.copyto(mos_ground[sl], grids['ground'][pasted].astype(np.float32).reshape(gh, gw), where=seen)
        p = int(np.searchsorted(path_t, t, side='right')) - 1
        path = paths[p] if p >= 0 else np.zeros((0, 2))
        goals = p + 1

        # Live window.
        g = grids['ground'][k].astype(np.float32).reshape(gh, gw)
        cost = grids['cost'][k].reshape(gh, gw)
        reason = grids['reason'][k].reshape(gh, gw)
        bev = cv2.resize(paint(g, cost, reason, res)[::-1], (side_px, side_px), interpolation=cv2.INTER_NEAREST)
        origin = grids['origin'][k]
        scale = side_px / (gw * res)

        def pix(xy, origin=origin, scale=scale, span=gh * res):
            xy = np.atleast_2d(xy)
            return np.stack([(xy[:, 0] - origin[0]) * scale, (span - (xy[:, 1] - origin[1])) * scale], axis=1)

        inside = (np.abs(rocks[:, 0] - origin[0] - gw * res / 2) < gw * res / 2) & \
            (np.abs(rocks[:, 1] - origin[1] - gh * res / 2) < gh * res / 2)
        tally = dict(lethal=0, missed=0, low=0)
        for x, y, radius, proud in rocks[inside]:
            c0 = np.floor((np.array([x - radius, y - radius]) - origin) / res).astype(int)
            c1 = np.ceil((np.array([x + radius, y + radius]) - origin) / res).astype(int)
            box = (slice(max(c0[1] - 1, 0), c1[1] + 1), slice(max(c0[0] - 1, 0), c1[0] + 1))
            if cost[box].size == 0 or (cost[box] != 255).mean() < 0.5:
                continue
            centre = tuple(pix([x, y])[0].astype(int))
            if proud < LETHAL_HEIGHT:
                tally['low'] += 1
                if proud >= 0.05:
                    cv2.circle(bev, centre, max(4, int(radius * scale) + 3), WHITE, 1, cv2.LINE_AA)
                continue
            hit = bool((cost[box] == 100).any())
            tally['lethal' if hit else 'missed'] += 1
            cv2.circle(bev, centre, max(4, int(radius * scale) + 3), GREEN if hit else MAGENTA, 2, cv2.LINE_AA)
        if len(path) > 1:
            cv2.polylines(bev, [pix(path).astype(np.int32)], False, PATH, 2, cv2.LINE_AA)
            cv2.circle(bev, tuple(pix(path[-1])[0].astype(int)), 6, PATH, -1, cv2.LINE_AA)
        trail = pix(est_xy[max(0, i - 6000):i + 1:10]).astype(np.int32)
        if len(trail) > 1:
            cv2.polylines(bev, [trail], False, GREEN, 1, cv2.LINE_AA)
        cv2.polylines(bev, [pix(BODY @ r2.T + pos).astype(np.int32)], True, (255, 255, 255), 2, cv2.LINE_AA)
        nose = pix(np.array([[0.495, 0.0], [0.9, 0.0]]) @ r2.T + pos).astype(int)
        cv2.line(bev, tuple(nose[0]), tuple(nose[1]), (255, 255, 255), 2, cv2.LINE_AA)
        text(bev, 'Cost map, 20 m window (live) and the path followed', (10, 24))
        frame[540:, :540] = bev

        # Everything seen so far.
        whole = paint(mos_ground, mos_cost, mos_reason, res)[::-1]
        whole = cv2.resize(whole, (int(size[0] * res * mos_scale), int(size[1] * res * mos_scale)),
                           interpolation=cv2.INTER_AREA)
        canvas = np.full((side_px, side_px, 3), UNKNOWN, np.uint8)
        canvas[:whole.shape[0], :whole.shape[1]] = whole[:side_px, :side_px]

        def mpix(xy):
            return pix(xy, lo, mos_scale, size[1] * res)

        track = mpix(est_xy[:i + 1:10]).astype(np.int32)
        if len(track) > 1:
            cv2.polylines(canvas, [track], False, GREEN, 1, cv2.LINE_AA)
        if len(path) > 1:
            cv2.polylines(canvas, [mpix(path).astype(np.int32)], False, PATH, 2, cv2.LINE_AA)
        cv2.circle(canvas, tuple(mpix(est_xy[0])[0].astype(int)), 6, (255, 255, 255), 1, cv2.LINE_AA)
        cv2.polylines(canvas, [mpix(BODY * 1.6 @ r2.T + pos).astype(np.int32)], True, (255, 255, 255), 2, cv2.LINE_AA)
        text(canvas, 'Cost of everything seen so far (circle = home)', (10, 24))
        frame[540:, 540:1080] = canvas

        panel = np.full((540, 840, 3), (24, 22, 20), np.uint8)
        known = cost != 255
        rows = [
            f't = {t - st[0]:5.0f} s   x{args.speed:g}        driven {travelled[i]:6.1f} m',
            f'paths planned so far: {goals} (a new one every 6 s and at each goal)',
            f'tilt {tilt[i]:4.1f} deg (truth)      SLAM position error {100 * error[i]:4.1f} cm (truth)',
            f'window: {100 * (cost[known] == 0).mean():3.0f}% free, {100 * ((cost[known] > 0) & (cost[known] < 100)).mean():3.0f}% costly, '
            f'{100 * (cost[known] == 100).mean():3.0f}% lethal of what is known',
            f'rocks of {100 * LETHAL_HEIGHT:.0f} cm+ in the window: {tally["lethal"]} lethal, {tally["missed"]} not lethal; '
            f'{tally["low"]} lower rocks',
        ]
        for j, s in enumerate(rows):
            text(panel, s, (16, 34 + 28 * j), 0.55)
        legend = [('free ground', (150, 150, 150), -1), ('costly: crossable at a price (low rocks, gentle slope)', (55, 170, 248), -1),
                  ('lethal: step (rock) of 7 cm or more above the ground', STEP, -1), ('lethal: slope', SLOPE, -1),
                  ('lethal: drop, or the unseen side of a step', DROP, -1), ('not seen yet', (60, 56, 52), -1),
                  ('path being followed and its goal', PATH, -1), ('driven track (SLAM)', GREEN, -1),
                  ('simulator rock of 7 cm+, lethal in the map', GREEN, 2),
                  ('simulator rock of 7 cm+, seen but not lethal', MAGENTA, 2),
                  ('simulator rock of 5-7 cm (crossable)', WHITE, 1)]
        for j, (label, col, fill) in enumerate(legend):
            y = 200 + 24 * j
            if fill < 0:
                cv2.rectangle(panel, (16, y), (32, y + 13), col, -1)
            else:
                cv2.circle(panel, (24, y + 6), 7, col, fill, cv2.LINE_AA)
            text(panel, label, (46, y + 12), 0.48)
        text(panel, 'Rings use the simulator\'s ground truth; the map and the path use none.', (16, 490), 0.48, (190, 190, 190))
        frame[540:, 1080:] = panel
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
