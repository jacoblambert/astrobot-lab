#!/usr/bin/env python3
"""README banner: one moment from the chase camera, cut in diagonal bands of the simulator view,
the rover's LiDAR obstacles and its cost map (same framing), under the title.

    banner.py <run dir> <sim time s> <out.jpg> [--crop y0 y1]
"""
import argparse
import json
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import film  # noqa: E402
import text as T  # noqa: E402
from core import H, Run, W  # noqa: E402

CSS = """
.ban{position:absolute;left:0;right:0;top:64px;text-align:center;color:#f3f6fa}
.ban .big{font:700 132px/1 'Space Grotesk';letter-spacing:.06em}
.ban .sub{margin-top:18px;font:500 30px/1.3 Inter;color:#c9d3de;letter-spacing:.01em}
.ban .ver{color:#3cceec}
.lab{position:absolute;bottom:%(lb)dpx;font:600 21px/1 'JetBrains Mono';letter-spacing:.22em;color:#e6edf5;
     background:rgba(10,14,20,.62);padding:10px 14px;border-radius:6px;white-space:nowrap}
.lab i{display:inline-block;width:9px;height:9px;border-radius:50%%;margin-right:10px;vertical-align:1px}
"""


def bands(x_cuts, slant, feather):
    """Weights (n bands x H x W) of vertical-ish bands split at x_cuts (at mid height), slanted."""
    yy, xx = np.mgrid[0:H, 0:W].astype(np.float32)
    xs = xx - (yy - H / 2) * slant
    edges = [np.clip((xs - c) / feather + 0.5, 0, 1) for c in x_cuts]  # 0 left of the cut, 1 right
    w, left = [], np.ones((H, W), np.float32)
    for e in edges:
        w.append(left - (left * e))
        left = left * e
    w.append(left)
    return np.stack(w), xs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run')
    ap.add_argument('t', type=float)
    ap.add_argument('out')
    ap.add_argument('--crop', type=int, nargs=2, default=[140, 940])
    a = ap.parse_args()
    run = Run(a.run)
    film.RUN = run
    ov = {'goal': True, 'path': True, 'trail': True, 'trail_t0': max(0.0, a.t - 60)}
    views = []
    for v in ('isaac', 'obstacles', 'cost'):
        shot = {'view': v, 'dur': 10.0, 'overlays': ov, 'mix': {'start': -10, 'dur': 0.1}}
        frame, _ = film.render_view(run, shot, 5.0, a.t)
        views.append(frame.astype(np.float32))
    cuts, slant = [W * 0.28, W * 0.65], -0.32
    wts, xs = bands(cuts, slant, 3.0)
    img = sum(wt[..., None] * v for wt, v in zip(wts, views))
    for c in cuts:  # a thin light seam on each cut
        seam = np.exp(-((xs - c) / 1.6) ** 2)[..., None]
        img = img * (1 - 0.55 * seam) + np.array([236, 206, 60], np.float32) * 0.55 * seam
    y0, y1 = a.crop
    # darken the top for the title
    yy = np.arange(H, dtype=np.float32)[:, None, None]
    img *= 1 - 0.55 * np.clip(1 - (yy - y0) / 360.0, 0, 1)
    img = np.clip(img, 0, 255).astype(np.uint8)
    lb = H - y1 + 34
    mid = lambda x0, x1: (x0 + x1) / 2 - ((y1 - 52) - H / 2) * slant  # noqa: E731
    xs_lab = [mid(0, cuts[0]), mid(cuts[0], cuts[1]), mid(cuts[1], W)]
    labs = [('SIMULATOR', '#9aa6b2'), ('WHAT IT SEES', '#ff4d5e'), ('WHERE IT CAN DRIVE', '#f2b83a')]
    body = (f'<div class="ban" style="top:{y0 + 58}px"><div class="big">ASTROBOT <span class="ver">0.2</span></div>'
            '<div class="sub">An autonomous lunar rover &middot; LiDAR SLAM, perception and planning on Space ROS</div></div>')
    for (s, col), x in zip(labs, xs_lab):
        body += f'<div class="lab" style="left:{x:.0f}px;transform:translateX(-50%)"><i style="background:{col}"></i>{s}</div>'
    T.over(img, T.page(body, CSS % {'lb': lb}))
    cv2.imwrite(a.out, img[y0:y1], [cv2.IMWRITE_JPEG_QUALITY, 92])
    print(json.dumps({'out': a.out, 'size': [W, y1 - y0]}))


if __name__ == '__main__':
    main()
