#!/usr/bin/env python3
"""World-view frames with mission overlays from a headless demo capture (demo_camera.py + depth).

Overlays are drawn in a top-down world texture (2.5 cm/px) and draped on the rendered ground: the frame's depth
back-projects every pixel to the world, and only pixels whose height matches the GT terrain receive the overlay,
so rocks and the rover hide it naturally. Goal beacons are vertical light pillars, depth-tested as well.

  render_world.py <cam dir> <spec.json> <out dir> [--t0 s] [--t1 s] [--every n]

spec.json keys (all optional except scene):
  scene        sim dir with clearance_tile.npz (GT terrain)
  disc         {"center": [x, y], "radius": 8}                       mission area (explore)
  cells        {"size": 2.0, "origin": [x, y], "radius": 8}          coverage cells filled as the rover visits them
  resource     {"centers": [[x, y, sigma, amp], ...], "threshold": 0.75, "radius": 19}   GT field + target contour
  goals        [{"x":, "y":, "t_sent":, "t_end":, "ok": true}, ...]  world frame, sim seconds
  past_goals   draw a dot at each reached goal (default true)
  trail        true                                                  GT trail (from the frames' rover poses)
  home         [x, y]
Writes <out dir>/NNNNNN.jpg (one per used capture frame) and index.jsonl (n, t).
"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFilter

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cam_project import Cam, Terrain  # noqa: E402

RES = 0.025          # texture metres per pixel
EXT = 40.0           # world extent covered by the texture (0..40 m)
N = int(EXT / RES)
CYAN = (60, 206, 236)
TEAL = (42, 178, 137)
GOLD = (250, 204, 21)
WHITE = (255, 255, 255)


def tex():
    return Image.new('RGBA', (N, N), (0, 0, 0, 0))


def to_px(x, y):
    return (x / RES, (EXT - y) / RES)


def circle(d, c, r, outline=None, fill=None, width=1):
    (x0, y0), (x1, y1) = to_px(c[0] - r, c[1] + r), to_px(c[0] + r, c[1] - r)
    d.ellipse((x0, y0, x1, y1), outline=outline, fill=fill, width=width)


def colormap(v):
    """0..1 -> RGBA: transparent dark teal through teal to gold; alpha grows with v."""
    v = np.clip(v, 0, 1)
    stops = np.array([[13, 60, 70], [42, 178, 137], [250, 204, 21], [255, 240, 170]], float)
    pos = np.array([0.0, 0.4, 0.8, 1.0])
    rgb = np.stack([np.interp(v, pos, stops[:, k]) for k in range(3)], -1)
    a = np.clip((v - 0.06) / 0.6, 0, 1) ** 0.75 * 0.7  # mid readings (a weak bump near 0.5) stay visible
    return np.concatenate([rgb, (a * 255)[..., None]], -1).astype(np.uint8)


class Static:
    """Overlays that do not change over time."""

    def __init__(self, spec):
        self.img = tex()
        d = ImageDraw.Draw(self.img)
        res = spec.get('resource')
        if res:
            xs = (np.arange(N) + 0.5) * RES
            X, Y = np.meshgrid(xs, EXT - xs)
            F = np.zeros_like(X)
            for cx, cy, s, a in res['centers']:
                F += a * np.exp(-0.5 * (((X - cx) / s) ** 2 + ((Y - cy) / s) ** 2))
            F /= F.max()
            self.field = F
            heat = Image.fromarray(colormap(F), 'RGBA')
            self.img = Image.alpha_composite(self.img, heat)
            d = ImageDraw.Draw(self.img)
            # target contour (field >= threshold): dashed gold ring, traced from the field
            th = res.get('threshold', 0.75)
            edge = (F >= th).astype(np.uint8)
            ring = (edge - np.array(Image.fromarray(edge * 255).filter(ImageFilter.MinFilter(9))) // 255) > 0
            yy, xx = np.nonzero(ring)
            ang = np.arctan2(yy - yy.mean(), xx - xx.mean())
            keep = (np.floor(ang / (2 * math.pi / 48)) % 2) == 0
            arr = np.array(self.img)
            arr[yy[keep], xx[keep]] = (*GOLD, 235)
            self.img = Image.fromarray(arr, 'RGBA')
            d = ImageDraw.Draw(self.img)
        disc = spec.get('disc')
        if disc:
            fill = tex()
            circle(ImageDraw.Draw(fill), disc['center'], disc['radius'], fill=(*CYAN, 26))
            self.img = Image.alpha_composite(self.img, fill)
            d = ImageDraw.Draw(self.img)
            circle(d, disc['center'], disc['radius'], outline=(*CYAN, 235), width=6)
        if spec.get('home'):
            circle(d, spec['home'], 0.55, outline=(*WHITE, 200), width=5)


class Dynamic:
    """Trail, visited cells and goal rings, updated with time."""

    def __init__(self, spec):
        self.spec = spec
        self.trail = tex()
        self.td = ImageDraw.Draw(self.trail)
        self.last = None
        c = spec.get('cells')
        self.cells = {}
        if c:
            ox, oy = c.get('origin', [0.0, 0.0])
            s = c['size']
            cx, cy = (spec.get('disc') or {}).get('center', spec.get('home', [20, 18]))
            for i in range(int(EXT / s) + 1):
                for j in range(int(EXT / s) + 1):
                    x, y = ox + (i + 0.5) * s, oy + (j + 0.5) * s
                    if math.hypot(x - cx, y - cy) <= c.get('radius', 8):
                        self.cells[(i, j)] = None  # visit time
        self.visited = tex()

    def update(self, t, rover):
        if rover is None:
            return
        x, y = rover[0], rover[1]
        if self.spec.get('trail'):
            if self.last is not None and math.hypot(x - self.last[0], y - self.last[1]) > 0.02:
                self.td.line([to_px(*self.last), to_px(x, y)], fill=(*WHITE, 110), width=4)
            if self.last is None or math.hypot(x - self.last[0], y - self.last[1]) > 0.02:
                self.last = (x, y)
        c = self.spec.get('cells')
        if c:
            s = c['size']
            ox, oy = c.get('origin', [0.0, 0.0])
            key = (int((x - ox) // s), int((y - oy) // s))
            if key in self.cells and self.cells[key] is None:
                self.cells[key] = t
                d = ImageDraw.Draw(self.visited)
                x0, y0 = to_px(ox + key[0] * s + 0.06, oy + (key[1] + 1) * s - 0.06)
                x1, y1 = to_px(ox + (key[0] + 1) * s - 0.06, oy + key[1] * s + 0.06)
                d.rectangle((x0, y0, x1, y1), fill=(*TEAL, 70), outline=(*TEAL, 150), width=3)

    def layer(self, t):
        img = Image.alpha_composite(self.visited, self.trail)
        d = ImageDraw.Draw(img)
        for g in self.spec.get('goals', []):
            if g['t_sent'] <= t <= g.get('t_end', 1e9):
                pulse = 0.5 + 0.5 * math.sin(t * 2.5)
                circle(d, (g['x'], g['y']), 0.45 + 0.12 * pulse, outline=(*GOLD, 255), width=7)
                circle(d, (g['x'], g['y']), 0.12, fill=(*GOLD, 255))
            elif self.spec.get('past_goals', True) and t > g.get('t_end', 1e9) and g.get('ok', True):
                circle(d, (g['x'], g['y']), 0.10, fill=(*GOLD, 140))
        return img


def drape(frame, depth, rec, layer_rgba, terrain, ds):
    """Alpha-blend the world texture onto ground pixels of the frame."""
    C = Cam(rec)
    h, w = depth.shape
    v, u = np.mgrid[0:h, 0:w]
    u = (u + 0.5) * ds
    v = (v + 0.5) * ds
    d = depth.astype(np.float32)
    xc = (u - C.w / 2) / C.f * d
    yc = -(v - C.h / 2) / C.f * d
    P = C.eye + np.stack([xc, yc, d], -1) @ C.R
    gz = terrain.height(P[..., 0], P[..., 1])
    ground = (np.abs(P[..., 2] - gz) < 0.06) & (d < 900)
    tx = np.clip((P[..., 0] / RES).astype(int), 0, N - 1)
    ty = np.clip(((EXT - P[..., 1]) / RES).astype(int), 0, N - 1)
    L = np.asarray(layer_rgba)
    samp = L[ty, tx].astype(np.float32)
    samp[..., 3] *= ground
    ov = Image.fromarray(samp.astype(np.uint8), 'RGBA').resize(frame.size, Image.BILINEAR)
    base = frame.convert('RGBA')
    return Image.alpha_composite(base, ov)


def beacons(img, depth, rec, spec, t, terrain, ds):
    """Gold pillar over the active goal, depth-tested against rocks and the rover. Drawn on its own layer without
    blending (segments overwrite, no stacking seams), width capped, faded out when the camera is close."""
    C = Cam(rec)
    glow = Image.new('RGBA', img.size, (0, 0, 0, 0))
    core = Image.new('RGBA', img.size, (0, 0, 0, 0))
    dg, dc = ImageDraw.Draw(glow), ImageDraw.Draw(core)
    for g in spec.get('goals', []):
        if not (g['t_sent'] <= t <= g.get('t_end', 1e9)):
            continue
        z0 = float(terrain.height(g['x'], g['y']))
        zs = np.linspace(z0, z0 + 1.8, 40)
        pts = np.stack([np.full_like(zs, g['x']), np.full_like(zs, g['y']), zs], 1)
        uv, dep = C.project(pts)
        for k in range(len(zs) - 1):
            (u0, v0), (u1, v1) = uv[k], uv[k + 1]
            if dep[k] <= 0:
                continue
            iu, iv = int(u0 / ds), int(v0 / ds)
            if 0 <= iv < depth.shape[0] and 0 <= iu < depth.shape[1] and depth[iv, iu] < dep[k] - 0.15:
                continue  # hidden behind a rock or the rover
            near = float(np.clip((dep[k] - 2.5) / 3.0, 0, 1))
            a = int(230 * (1 - k / len(zs)) ** 1.4 * near)
            if a <= 2:
                continue
            wpx = int(np.clip(C.f * 0.06 / dep[k], 2, 10))
            dg.line([(u0, v0), (u1, v1)], fill=(*GOLD, a // 4), width=wpx * 3)
            dc.line([(u0, v0), (u1, v1)], fill=(*GOLD, a), width=wpx)
    return Image.alpha_composite(Image.alpha_composite(img, glow), core)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('cam')
    ap.add_argument('spec')
    ap.add_argument('out')
    ap.add_argument('--t0', type=float, default=-1e9)
    ap.add_argument('--t1', type=float, default=1e9)
    ap.add_argument('--every', type=int, default=1)
    ap.add_argument('--chunk', default='0/1', help='i/N: render frames k with k %% N == i (chunk 0 writes the full index)')
    ap.add_argument('--force', action='store_true')
    a = ap.parse_args()
    cam = Path(a.cam)
    spec = json.loads(Path(a.spec).read_text())
    terrain = Terrain(Path(spec['scene']) / 'clearance_tile.npz')
    static = Static(spec)
    dyn = Dynamic(spec)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    ci, cn = (int(v) for v in a.chunk.split('/'))
    idx = open(out / 'index.jsonl', 'w') if ci == 0 else None
    m = -1
    recs = [json.loads(l) for l in (cam / 'frames.jsonl').read_text().splitlines() if l.strip()]
    for k, rec in enumerate(recs):
        t = rec['t']
        dyn.update(t, rec.get('rover'))
        if t < a.t0 or t > a.t1 or k % a.every:
            continue
        m += 1
        if idx:
            idx.write(json.dumps(dict(n=rec['n'], t=t)) + '\n')
        if m % cn != ci or (not a.force and (out / f"{rec['n']:06d}.jpg").exists()):
            continue
        dp = cam / f"{rec['n']:06d}_depth.npz"
        frame = Image.open(cam / f"{rec['n']:06d}.jpg")
        if dp.exists():
            depth = np.load(dp)['depth'].astype(np.float32)
            ds = rec.get('depth_ds', 2)
            layer = Image.alpha_composite(static.img, dyn.layer(t))
            img = drape(frame, depth, rec, layer, terrain, ds)
            img = beacons(img, depth, rec, spec, t, terrain, ds)
        else:
            img = frame.convert('RGBA')
        img.convert('RGB').save(out / f"{rec['n']:06d}.jpg", quality=92)
    print(out, 'done')


if __name__ == '__main__':
    main()
