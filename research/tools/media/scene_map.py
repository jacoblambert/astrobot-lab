#!/usr/bin/env python3
"""Top-down maps of surveyed worlds (scene_survey.sh output) to choose demo worlds.

  scene_map.py <survey dir> <out.png> [--cols 6]

Each tile: GT terrain (hillshade), rock footprints coloured by height above ground, the spawn (home) and the
8 m mission disc. Printed per seed: rocks, rocks >= 0.10 m inside the disc and within 12 m, the nearest rock
to home, and the narrowest gap between two rocks >= 0.10 m inside 12 m (edge to edge of their footprints).
"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cam_project import Terrain  # noqa: E402

HOME = (19.875, 18.133)
PX = 18  # pixels per metre


def rocks(scene_dir, terrain):
    out = []
    for o in json.loads((scene_dir / 'natural_scene.json').read_text())['objects']:
        lo, hi = np.array(o['minimum']), np.array(o['maximum'])
        cx, cy = (lo[:2] + hi[:2]) / 2
        h = hi[2] - float(terrain.height(cx, cy))
        r = max(hi[0] - lo[0], hi[1] - lo[1]) / 2
        out.append((cx, cy, r, h, lo, hi))
    return out


def tile(scene_dir, label):
    T = Terrain(scene_dir / 'clearance_tile.npz')
    g = np.nan_to_num(T.grid, nan=float(np.nanmean(T.grid)))
    gy, gx = np.gradient(g, T.res)
    shade = np.clip(0.55 + 0.9 * (-gx * 0.6 - gy * 0.8) / np.sqrt(1 + gx ** 2 + gy ** 2), 0, 1)
    img = Image.fromarray((shade[::-1] * 150 + 30).astype(np.uint8)).convert('RGB').resize((40 * PX, 40 * PX))
    d = ImageDraw.Draw(img)
    to = lambda x, y: (x * PX, (40 - y) * PX)  # noqa: E731
    R = rocks(scene_dir, T)
    for cx, cy, r, h, lo, hi in R:
        c = (120, 120, 120) if h < 0.1 else (236, 72, 153) if h < 0.3 else (250, 204, 21)
        a, b = to(lo[0], hi[1]), to(hi[0], lo[1])
        d.rectangle((a, b), fill=c)
    for rad, col in ((8, (60, 206, 236)), (12, (90, 90, 110))):
        a, b = to(HOME[0] - rad, HOME[1] + rad), to(HOME[0] + rad, HOME[1] - rad)
        d.ellipse((a, b), outline=col, width=2)
    hx, hy = to(*HOME)
    d.ellipse((hx - 6, hy - 6, hx + 6, hy + 6), fill=(255, 255, 255))
    d.text((8, 6), label, fill=(255, 255, 255), font=ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 28))
    big = [(cx, cy, r, h, lo, hi) for cx, cy, r, h, lo, hi in R if h >= 0.1]
    dist = lambda p: math.hypot(p[0] - HOME[0], p[1] - HOME[1])  # noqa: E731
    in8 = [p for p in big if dist(p) <= 8]
    in12 = [p for p in big if dist(p) <= 12]
    gap = math.inf
    for i, p in enumerate(in12):
        for q in in12[i + 1:]:
            dx = max(q[4][0] - p[5][0], p[4][0] - q[5][0], 0)
            dy = max(q[4][1] - p[5][1], p[4][1] - q[5][1], 0)
            gap = min(gap, math.hypot(dx, dy))
    near = min((dist(p) - p[2] for p in big), default=math.inf)
    return img, dict(rocks=len(R), big=len(big), in8=len(in8), in12=len(in12), nearest=round(near, 1), min_gap=round(gap, 2))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('survey')
    ap.add_argument('out')
    ap.add_argument('--cols', type=int, default=6)
    a = ap.parse_args()
    dirs = sorted((p for p in Path(a.survey).glob('seed*') if (p / 'natural_scene.json').exists()),
                  key=lambda p: int(p.name[4:]))
    tiles = []
    print(f"{'seed':>6} {'rocks':>6} {'>=10cm':>7} {'in 8m':>6} {'in 12m':>7} {'nearest':>8} {'min gap':>8}")
    for p in dirs:
        img, m = tile(p, p.name)
        tiles.append(img)
        print(f"{p.name[4:]:>6} {m['rocks']:>6} {m['big']:>7} {m['in8']:>6} {m['in12']:>7} {m['nearest']:>8} {m['min_gap']:>8}")
    w = 40 * PX
    rows = math.ceil(len(tiles) / a.cols)
    sheet = Image.new('RGB', (min(len(tiles), a.cols) * w, rows * w), (0, 0, 0))
    for k, t in enumerate(tiles):
        sheet.paste(t, ((k % a.cols) * w, (k // a.cols) * w))
    sheet.save(a.out, quality=88)


if __name__ == '__main__':
    main()
