#!/usr/bin/env python3
"""
Release film from one capture and an edit list.

  film.py <edit.json> <out.mp4> [--workers 8] [--crf 16] [--from s] [--to s]
  film.py <edit.json> --review "3.5,12,40" <sheet.jpg>     frames at those video times, as a sheet

The edit list (JSON): {"run": <capture dir>, "fps": 30, "shots": [shot, ...]}. A shot:
  view      isaac | cloud | obstacles | cost | card
  dur       video seconds
  speed     sim seconds per video second (ramped smoothly into the next shot's speed)
  t0        sim start (optional: a jump; otherwise the sim clock continues from the previous shot)
  in        {"type": "dissolve" | "cut", "dur": s}: blend from the previous shot's view at the same sim time
  cam       "chase" (the simulator camera's recorded pose) | {"top": {...}} | {"crane": {"to": {"top": {...}},
            "start": s, "dur": s, "arc": m}}; top: {"center": "rover" | [x, y], "height": m, "back": m}
  mix       obstacles only: {"start": s, "dur": s} morphs the point colours from height to verdict
  overlays  {"goal": true, "path": true, "trail": true}; rings: {"start": s, "dur": s} fades in the
            simulator's rocks as rings (evidence, ground truth)
  tag, tag_colour, lower [title, sub], legend (name), hud (clock + speed + goal counter), title {big, ver, sub}
  card      {kicker, title, sub, metrics [[value, unit, label]], foot} for view card
Every synthetic view is rendered from the same camera as the simulator frame it replaces, so a
dissolve keeps the framing; the rover's own pixels are cut out of the simulator frame (depth) and
laid over synthetic views seen from the chase camera.
"""
import argparse
import json
import math
import multiprocessing as mp
import os
import shutil
import subprocess
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import text as T  # noqa: E402
import views as V  # noqa: E402
import core  # noqa: E402
from core import Camera, Run, ease, lerp_camera  # noqa: E402

W, H = 1920, 1080
LEGENDS = {
    'cloud': [('sw', '#6ed7eb', 'LiDAR points, registered on the SLAM poses'),
              ('sw', '#f4fbff', 'newest sweep')],
    'obstacles': [('sw', '#f03c50', 'obstacle: stands 7 cm or more above the ground'),
                  ('sw', '#fa9a2a', 'costly: low rock or gentle slope'),
                  ('sw', '#1e4a5a', 'ground')],
    'cost': [('sw', '#7c8086', 'free'), ('sw', '#f5c65a', 'costly (crossable at a price)'),
             ('sw', '#f03c50', 'lethal: step of 7 cm or more'), ('sw', '#3cdcff', 'path being followed')],
    'rings': [('ring', '#5aeb5a', "simulator rock 7 cm+, lethal in the rover's map"),
              ('ring', '#ff3cff', 'simulator rock 7 cm+, not lethal in the map')],
}
VIEW_TAGS = {'isaac': ('SIMULATOR VIEW', '#e6edf5'), 'cloud': ("ROVER'S LIDAR MAP", '#6ed7eb'),
             'obstacles': ("ROVER'S OBSTACLES", '#f03c50'), 'cost': ("ROVER'S COST MAP", '#f5c65a')}


# ------------------------------------------------------------------------------------ timeline


class Timeline:
    def __init__(self, edit):
        self.fps = edit.get('fps', 30)
        self.shots = edit['shots']
        start, n = 0.0, 0
        for s in self.shots:
            s['start'] = start
            s['end'] = start + s['dur']
            start = s['end']
        self.duration = start
        self.n = int(round(self.duration * self.fps))
        # sim time per frame: per-shot speed, smoothed across boundaries that are not jumps
        speed = np.zeros(self.n)
        jump = np.zeros(self.n, bool)
        shot_of = np.zeros(self.n, int)
        for k, s in enumerate(self.shots):
            a, b = int(round(s['start'] * self.fps)), int(round(s['end'] * self.fps))
            speed[a:b] = s.get('speed', 1.0) if s['view'] != 'card' else 0.0
            shot_of[a:b] = k
            if 't0' in s:
                jump[a] = True
        seg_start = np.r_[np.nonzero(jump)[0], self.n]
        sm = speed.copy()
        sigma = 0.35 * self.fps
        for a, b in zip(np.r_[0, seg_start[:-1]], seg_start):
            if b - a < 2:
                continue
            x = speed[a:b]
            r = int(3 * sigma)
            k = np.exp(-0.5 * (np.arange(-r, r + 1) / sigma) ** 2)
            k /= k.sum()
            xp = np.r_[np.full(r, x[0]), x, np.full(r, x[-1])]
            sm[a:b] = np.convolve(xp, k, mode='valid')
        sim = np.zeros(self.n)
        t = 0.0
        for i in range(self.n):
            s = self.shots[shot_of[i]]
            if jump[i]:
                t = s['t0']
            sim[i] = t
            t += sm[i] / self.fps
        self.sim, self.shot_of = sim, shot_of
        for k, s in enumerate(self.shots):
            a = int(round(s['start'] * self.fps))
            s['sim0'] = sim[min(a, self.n - 1)]

    def at(self, i):
        k = self.shot_of[i]
        return k, self.shots[k], i / self.fps - self.shots[k]['start'], self.sim[i]


# ------------------------------------------------------------------------------------ cameras


def smoothed_rover(run, t, window=3.0):
    ts = np.linspace(t - window / 2, t + window / 2, 13)
    p = np.array([run.est_pose(x)[:3, 3] for x in ts])
    return p.mean(axis=0)


def top_camera(run, t, spec):
    c = spec.get('center', 'rover')
    if c == 'rover':
        p = smoothed_rover(run, t)
    else:
        p = np.array([c[0], c[1], float(run.ground_z(np.array([c]))[0])])
    h = spec.get('height', 24.0)
    back = spec.get('back', 0.35 * h * 0.0 + 1.0)
    fov = spec.get('fov', 46.0)
    yaw = math.radians(spec.get('yaw', 90.0))  # direction the image's "up" points to (world)
    eye = p + np.array([-back * math.cos(yaw), -back * math.sin(yaw), h])
    target = p
    return Camera(eye, target, 0.5 * W / math.tan(math.radians(fov) / 2), yaw_up=yaw)


def resolve_camera(run, spec, t):
    """(camera, is_chase) of a static camera spec: "chase" or {"top": {...}}."""
    if spec == 'chase':
        return run.camera(t), True
    if 'top' in spec:
        return top_camera(run, t, spec['top']), False
    raise ValueError(spec)


def shot_camera(run, shot, local, t):
    """Camera of a shot. cam: a static spec, {"crane": {"to": spec, ...}} (from the chase camera),
    or {"move": {"from": spec, "to": spec, "start": s, "dur": s, "arc": m}}."""
    cam = shot.get('cam', 'chase')
    if cam == 'chase' or 'top' in cam:
        return resolve_camera(run, cam, t)
    mv = cam.get('move') or dict(cam['crane'], **{'from': 'chase'})
    s = ease((local - mv.get('start', 0.0)) / max(1e-3, mv.get('dur', 3.0)))
    a, ca = resolve_camera(run, mv['from'], t)
    b, cb = resolve_camera(run, mv['to'], t)
    if s <= 0:
        return a, ca
    if s >= 1:
        return b, cb
    if 'turn' not in mv:  # fixed once per move, from both ends at the shot's start
        a0, _ = resolve_camera(run, mv['from'], shot['sim0'])
        b0, _ = resolve_camera(run, mv['to'], shot['sim0'])
        mv['turn'] = (b0.yaw_up - a0.yaw_up + math.pi) % (2 * math.pi) - math.pi
    return lerp_camera(a, b, s, arc=mv.get('arc', 0.0), turn=mv['turn']), False


# ------------------------------------------------------------------------------------ render


RUN = None
ATLAS = None
TEXT = {}


def overlay_img(key, fn):
    if key not in TEXT:
        TEXT[key] = fn()
    return TEXT[key]


def render_view(run, shot, local, t):
    """(frame uint8, depth or None) of one shot's view at sim time t."""
    view = shot['view']
    if view == 'card':
        c = shot['card']
        img = overlay_img(('card', json.dumps(c)), lambda: T.card(c.get('kicker', ''), c.get('title', ''), c.get('sub', ''),
                                                                    c.get('metrics', ()), c.get('foot', '')))
        return img[:, :, :3].copy(), None
    cam, is_chase = shot_camera(run, shot, local, t)
    ov = shot.get('overlays', {})
    if view == 'isaac':
        frame = V.grade(run.image(t), **shot.get('grade', {}))
        depth = run.depth(t)
        layer = V.Layer(cam)
        V.overlays(run, t, cam, layer, show_goal=ov.get('goal', True), show_path=ov.get('path', True),
                   show_trail=ov.get('trail', True), trail_t0=ov.get('trail_t0'), show_past=ov.get('past', False))
        if shot.get('disc'):
            disc(run, layer, shot['disc'])
        frame = layer.composite(frame, depth).astype(np.uint8)
        return frame, depth
    if view in ('cloud', 'obstacles'):
        mix = 0.0
        if view == 'obstacles':
            m = shot.get('mix', {'start': 0, 'dur': 0.01})
            mix = ease((local - m.get('start', 0)) / max(1e-3, m.get('dur', 1.0)))
        radial = None
        if view == 'obstacles' and shot.get('mix', {}).get('radial'):
            radial = mix * shot['mix']['radial']
        frame, depth = V.render_points(run, t, cam, mode='class' if mix > 0 else 'height', mix=mix, mix_radius=radial,
                                       rover=is_chase and run.depth(t) is None,
                                       fresh_s=shot.get('fresh', 0.6) if view == 'cloud' else 0.3)
    elif view == 'cost':
        frame, depth = V.render_cost(run, t, cam, rover=is_chase and run.depth(t) is None,
                                     fog_amount=0.6 * float(np.clip((14.0 - (cam.eye[2] - run.home[2])) / 8.0, 0, 1)))
    else:
        raise ValueError(view)
    layer = V.Layer(cam)
    V.overlays(run, t, cam, layer, show_goal=ov.get('goal', True), show_path=ov.get('path', view == 'cost'),
               show_trail=ov.get('trail', False), trail_t0=ov.get('trail_t0'), show_past=ov.get('past', False))
    rg = shot.get('rings')
    if rg:
        a = ease((local - rg.get('start', 0)) / max(1e-3, rg.get('dur', 1.0)))
        if a > 0:
            V.rings_layer(run, t, cam, layer, alpha=a)
    if shot.get('disc'):
        disc(run, layer, shot['disc'])
    if not is_chase:
        footprint(run, t, layer)
    frame = layer.composite(frame, depth, glow=0.45).astype(np.uint8)
    if is_chase:
        d = run.depth(t)
        if d is not None:
            m = V.rover_cutout(run, t, cam, d)
            if m is not None:
                src = V.grade(run.image(t))
                frame = (frame * (1 - m[..., None]) + src * m[..., None]).astype(np.uint8)
    return frame, depth


def disc(run, layer, spec, alpha=1.0):
    c = run.home[:2] if spec.get('center', 'home') == 'home' else np.array(spec['center'], float)
    r = spec.get('radius', 8.0)
    a = np.linspace(0, 2 * np.pi, 1400, endpoint=False)
    xy = np.c_[c[0] + r * np.cos(a), c[1] + r * np.sin(a)]
    dash = (np.arange(len(a)) // 14) % 2 == 0  # dashed, light: not to be read as a plan or a cost
    layer.add(np.c_[xy, run.ground_z(xy) + 0.05][dash], np.array([235, 228, 226], np.float32), 0.03,
              alpha=0.75 * alpha, min_px=2)
    hm = np.c_[c[0] + 0.35 * np.cos(a[::10]), c[1] + 0.35 * np.sin(a[::10])]
    layer.add(np.c_[hm, run.ground_z(hm) + 0.04], np.array([240, 240, 240], np.float32), 0.025, alpha=0.9 * alpha)


def footprint(run, t, layer):
    pose = run.est_pose(t)
    c = np.array([[0.5, 0.34], [0.5, -0.34], [-0.5, -0.34], [-0.5, 0.34]])
    xy = c @ pose[:2, :2].T + pose[:2, 3]
    z = float(run.ground_z(pose[None, :2, 3])[0]) + 0.35
    layer.add_polygon(np.c_[xy, np.full(4, z)], np.array([235, 240, 245], np.float32), alpha=0.95)
    nose = np.array([[0.5, 0.0], [0.25, 0.18], [0.25, -0.18]]) @ pose[:2, :2].T + pose[:2, 3]
    layer.add_polygon(np.c_[nose, np.full(3, z + 0.01)], np.array([30, 190, 235], np.float32), alpha=1.0)


def text_alpha(local, dur, fade=0.5, start=0.0, end=None):
    end = dur if end is None else end
    return float(np.clip(min((local - start) / fade, (end - local) / fade), 0, 1))


def hud(frame, run, shot, local, t, speed):
    global ATLAS
    if ATLAS is None:
        ATLAS = T.Atlas(24)
    a = text_alpha(local, shot['dur'], 0.4)
    if shot.get('hud', True) and a > 0:
        m = int(t // 60), int(t % 60)
        s = f'SIM {m[0]:02d}:{m[1]:02d}'
        sp = f'×{speed:.0f}' if speed >= 1.5 else ('×1' if speed > 0.5 else '')
        gi, g = run.goal_at(t)
        total = len(run.goals)
        line2 = ''
        if shot.get('goals', True) and total:
            line2 = f'GOAL {min(gi + 1, total)}/{total}' if g is not None else (f'GOAL {gi}/{total}' if gi else '')
        w = ATLAS.cell * max(len(s) + len(sp) + 2, len(line2)) + 36
        x1 = W - 44
        T.box(frame, x1 - w, 40, x1, 40 + ATLAS.line + 18 + (ATLAS.line if line2 else 0), alpha=0.72 * a)
        ATLAS.draw(frame, s, x1 - w + 18, 49, alpha=a)
        if sp:
            ATLAS.draw(frame, sp, x1 - 18, 49, colour=(236, 206, 60), align='right', alpha=a)
        if line2:
            ATLAS.draw(frame, line2, x1 - w + 18, 49 + ATLAS.line, colour=(60, 190, 255), alpha=a)


def texts(frame, shot, local):
    dur = shot['dur']
    tg = shot.get('tag')
    if tg is None and shot['view'] in VIEW_TAGS:
        tg = VIEW_TAGS[shot['view']]
    if tg:
        label, colour = (tg, shot.get('tag_colour', '#3cceec')) if isinstance(tg, str) else tg
        T.over(frame, overlay_img(('tag', label, colour), lambda: T.tag(label, colour)), text_alpha(local, dur, 0.4))
    lw = shot.get('lower')
    if lw:
        st, en = shot.get('lower_at', [0.6, dur - 0.4])
        T.over(frame, overlay_img(('low', tuple(lw)), lambda: T.lower(lw[0], lw[1] if len(lw) > 1 else '')),
               text_alpha(local, dur, 0.45, st, en))
    lg = shot.get('legend')
    if lg:
        st, en = shot.get('legend_at', [0.8, dur - 0.4])
        T.over(frame, overlay_img(('leg', lg), lambda: T.legend(LEGENDS[lg])), text_alpha(local, dur, 0.45, st, en))
    tt = shot.get('title')
    if tt:
        st, en = tt.get('at', [0.4, dur - 0.6])
        va = text_alpha(local, dur, 0.8, st, en) * tt.get('dim', 0.55)
        if va > 0:
            yy, xx = np.mgrid[0:H, 0:W]
            r = np.sqrt(((xx - W / 2) / (W * 0.55)) ** 2 + ((yy - H * 0.45) / (H * 0.6)) ** 2)
            k = 1 - va * np.clip(1.15 - 0.5 * r, 0.35, 1.0)
            frame[:] = (frame * k[..., None]).astype(np.uint8)
        T.over(frame, overlay_img(('title', json.dumps(tt)), lambda: T.title(tt['big'], tt['ver'], tt['sub'])),
               text_alpha(local, dur, 0.8, st, en))


def pulse(run, prev, shot, local, t, frame, tr):
    """Reveal the new view in a ring spreading from the rover over the ground (a LiDAR pulse)."""
    pframe, pdepth = render_view(run, prev, prev['dur'], t)
    cam, _ = shot_camera(run, shot, local, t)
    d = run.depth(t) if pdepth is None else pdepth
    if d is None:
        a = ease(local / tr.get('dur', 1.5))
        return cv2.addWeighted(pframe, 1 - a, frame, a, 0)
    d = cv2.resize(d.astype(np.float32), (W, H), interpolation=cv2.INTER_NEAREST)
    vs, us = np.mgrid[0:H, 0:W]
    rays = cam.rays(us.astype(np.float32) + 0.5, vs.astype(np.float32) + 0.5)
    zc = rays @ cam.R[2]
    dd = np.where(np.isfinite(d), d, 200.0)
    pts = cam.eye + rays * (dd / np.maximum(zc, 1e-3))[..., None]
    rover = run.est_pose(t)[:2, 3]
    dist = np.linalg.norm(pts[..., :2] - rover, axis=-1)
    dist[~np.isfinite(d)] = tr.get('sky', 60.0)  # sky goes last
    r = ease(local / tr.get('dur', 1.5)) * tr.get('radius', 40.0)
    m = np.clip((r - dist) / 1.0, 0, 1)[..., None]
    band = np.exp(-((dist - r) / 0.45) ** 2)[..., None] * (r > 0.2) * (1 - local / tr.get('dur', 1.5))
    out = pframe.astype(np.float32) * (1 - m) + frame.astype(np.float32) * m
    out += band * np.array([255, 235, 120], np.float32) * 0.7
    return np.clip(out, 0, 255).astype(np.uint8)


def render_frame(tl, i):
    run = RUN
    k, shot, local, t = tl.at(i)
    frame, _ = render_view(run, shot, local, t)
    tr = shot.get('in', {'type': 'cut'})
    if k > 0 and tr.get('type') == 'pulse' and local < tr.get('dur', 1.5):
        frame = pulse(run, tl.shots[k - 1], shot, local, t, frame, tr)
    elif k > 0 and tr.get('type') == 'dissolve' and local < tr.get('dur', 1.0):
        prev = tl.shots[k - 1]
        plocal = prev['dur'] + local
        pframe, _ = render_view(run, prev, min(plocal, prev['dur']), t)
        a = ease(local / tr.get('dur', 1.0))
        if prev['view'] == 'card' and shot['view'] == 'card':  # text over text: dip through the background
            bg = np.full_like(frame, 0)
            bg[:] = np.array(core.BG).reshape(1, 1, 3).astype(np.uint8)
            frame = cv2.addWeighted(pframe, 1 - 2 * a, bg, 2 * a, 0) if a < 0.5 else \
                cv2.addWeighted(bg, 2 - 2 * a, frame, 2 * a - 1, 0)
        else:
            frame = cv2.addWeighted(pframe, 1 - a, frame, a, 0)
        # text of the outgoing shot fades with it
    speed = shot.get('speed', 1.0)
    if shot['view'] != 'card':
        hud(frame, run, shot, local, t, speed)
    texts(frame, shot, local)
    # global fade from/to black at the ends
    tv = i / tl.fps
    fade = min(1.0, tv / 0.6, (tl.duration - tv) / 0.8)
    if fade < 1:
        frame = (frame.astype(np.float32) * max(0.0, fade)).astype(np.uint8)
    return frame


def worker(args):
    edit, frames_dir, idx = args
    global RUN
    if RUN is None:
        RUN = Run(edit['run'], edit.get('cam', 'chase'))
    tl = Timeline(json.loads(json.dumps(edit)))
    for i in idx:
        p = os.path.join(frames_dir, f'{i:06d}.jpg')
        if os.path.exists(p):
            continue
        f = render_frame(tl, i)
        cv2.imwrite(p + '.tmp.jpg', f, [cv2.IMWRITE_JPEG_QUALITY, 96])
        os.replace(p + '.tmp.jpg', p)
    return len(idx)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('edit')
    ap.add_argument('out')
    ap.add_argument('--workers', type=int, default=8)
    ap.add_argument('--crf', type=int, default=16)
    ap.add_argument('--frames', help='frame cache dir (default: next to the output)')
    ap.add_argument('--fresh', action='store_true', help='delete cached frames first')
    ap.add_argument('--review', help='comma-separated video times: write a contact sheet to out')
    ap.add_argument('--from', dest='t_from', type=float, default=0.0)
    ap.add_argument('--to', dest='t_to', type=float)
    args = ap.parse_args()
    edit = json.load(open(args.edit))
    tl = Timeline(json.loads(json.dumps(edit)))
    print(f'{len(tl.shots)} shots, {tl.duration:.1f} s, {tl.n} frames; sim {tl.sim[0]:.1f} -> {tl.sim[-1]:.1f}')
    for s in tl.shots:
        print(f"  {s['start']:6.1f}-{s['end']:6.1f}  {s['view']:9s} sim {s['sim0']:7.1f}  {s.get('name', '')}")
    global RUN
    if args.review:
        RUN = Run(edit['run'], edit.get('cam', 'chase'))
        times = [float(x) for x in args.review.split(',')]
        tiles = []
        for tv in times:
            i = min(tl.n - 1, int(round(tv * tl.fps)))
            f = render_frame(tl, i)
            cv2.putText(f, f'{tv:.1f}s', (W - 260, H - 40), 0, 1.6, (0, 255, 255), 3)
            tiles.append(f)
        if len(tiles) == 1:
            cv2.imwrite(args.out, tiles[0])
        else:
            cols = 2
            small = [cv2.resize(x, (W // 2, H // 2), interpolation=cv2.INTER_AREA) for x in tiles]
            while len(small) % cols:
                small.append(np.zeros_like(small[0]))
            rows = [np.hstack(small[r:r + cols]) for r in range(0, len(small), cols)]
            cv2.imwrite(args.out, np.vstack(rows), [cv2.IMWRITE_JPEG_QUALITY, 92])
        return
    frames = args.frames or os.path.splitext(args.out)[0] + '_frames'
    if args.fresh and os.path.isdir(frames):
        shutil.rmtree(frames)
    os.makedirs(frames, exist_ok=True)
    a = int(args.t_from * tl.fps)
    b = tl.n if args.t_to is None else min(tl.n, int(args.t_to * tl.fps))
    idx = np.arange(a, b)
    chunks = np.array_split(idx, max(1, args.workers * 6))
    with mp.get_context('fork').Pool(args.workers) as pool:
        done = 0
        for n in pool.imap_unordered(worker, [(edit, frames, list(c)) for c in chunks if len(c)]):
            done += n
            print(f'\r  {done}/{len(idx)} frames', end='', flush=True)
    print()
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-framerate', str(tl.fps), '-i', os.path.join(frames, '%06d.jpg'),
                    '-c:v', 'libx264', '-preset', 'slow', '-crf', str(args.crf), '-pix_fmt', 'yuv420p',
                    '-movflags', '+faststart', args.out], check=True)
    print('wrote', args.out)


if __name__ == '__main__':
    main()
