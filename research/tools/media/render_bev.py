#!/usr/bin/env python3
"""Bird's-eye render of a demo capture (demo_recorder.py output) from the robot's own estimate only:
the terrain node's global costmap (estimated traversability), the SLAM trail, the Nav2 plan, the
goal and the rover footprint. No ground truth. Frames follow the rover, north up, on the same
timeline as render_chase.py (same --start/--speed/--fps), so compose_demo.py can pair them.

  render_bev.py runs/media/raw/<capture> --out runs/media/bev_<name> --start <t0> --speed 8
"""
import argparse
import math
import subprocess
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from render_chase import load

W, H, SS = 1920, 1080, 2
PX_PER_M = 72.0
BG = np.array([5, 10, 18], np.uint8)              # ops-bg-map: unknown ground
FREE = np.array([20, 52, 62], np.uint8)           # seen and free: dim map-explore-free
COST_LO = np.array([44, 34, 78], np.float32)      # low cost: dim violet
COST_HI = np.array([168, 85, 247], np.float32)    # map-cost-high
LETHAL = np.array([255, 84, 150], np.uint8)       # obstacles, same pink as the 3D view
GRID = (120, 150, 190, 34)                        # faint 1 m grid
TRAIL = (94, 234, 212)
PLAN = (232, 121, 249)


def colourise(grid):
    """int8 costmap -> RGB (rows = +y). -1 unknown, 0 free, 1..98 cost ramp, >= 99 occupied."""
    g = grid.astype(np.int16)
    out = np.empty(g.shape + (3,), np.uint8)
    out[:] = BG
    out[g == 0] = FREE
    mid = (g > 0) & (g < 99)
    a = (g[mid] / 98.0)[:, None] ** 1.3
    out[mid] = (COST_LO * (1 - a) + COST_HI * a).astype(np.uint8)
    out[g >= 99] = LETHAL
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("capture", type=Path)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--speed", type=float, default=8.0)
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--start", type=float, default=None)
    ap.add_argument("--end", type=float, default=None)
    ap.add_argument("--frames", default="")
    ap.add_argument("--chunk", default="0/1")
    ap.add_argument("--force", action="store_true")
    args = ap.parse_args()
    slam, plans, goals, _, costmaps = load(args.capture)
    cm_t = np.array([c[0] for c in costmaps])
    t0 = args.start if args.start is not None else (goals[0][0] - 3.0 if goals else slam[0, 0])
    t1 = args.end if args.end is not None else slam[-1, 0]
    n = int((t1 - t0) * args.fps / args.speed)
    only = {int(v) for v in args.frames.split(",") if v}
    frames = args.out / "frames"
    frames.mkdir(parents=True, exist_ok=True)
    w, h, s = W * SS, H * SS, PX_PER_M * SS
    cache = {}
    cx_s = cy_s = None
    for k in range(n):
        t = t0 + k * args.speed / args.fps
        j = min(np.searchsorted(slam[:, 0], t), len(slam) - 1)
        _, x, y, _, yaw = slam[j]
        if cx_s is None:
            cx_s, cy_s = x, y
        cx_s += 0.08 * (x - cx_s)
        cy_s += 0.08 * (y - cy_s)
        ci_, cn_ = (int(v) for v in args.chunk.split("/"))
        if (only and k not in only) or (not only and k * cn_ // n != ci_) or (not args.force and (frames / f"f{k:05d}.png").exists()):
            continue

        def px(px_, py_):
            return w / 2 + (px_ - cx_s) * s, h / 2 - (py_ - cy_s) * s

        ci = np.searchsorted(cm_t, t, side="right") - 1
        im = Image.new("RGB", (w, h), tuple(int(v) for v in BG))
        if ci >= 0:
            p = costmaps[ci][1]
            if p not in cache:
                with np.load(p) as d:
                    cache.clear()
                    cache[p] = (Image.fromarray(colourise(d["data"])[::-1]), float(d["res"]), float(d["ox"]),
                                float(d["oy"]), d["data"].shape)
            cimg, res, ox, oy, shp = cache[p]
            # affine from output pixel to costmap pixel (image row 0 = top = max y)
            top_y = oy + shp[0] * res
            a = 1.0 / (s * res)
            c0 = ((cx_s - w / 2 / s) - ox) / res
            f0 = (top_y - (cy_s + h / 2 / s)) / res
            layer = cimg.transform((w, h), Image.AFFINE, (a, 0, c0, 0, a, f0), resample=Image.NEAREST,
                                   fillcolor=tuple(int(v) for v in BG))
            im = layer
        dr = ImageDraw.Draw(im, "RGBA")
        # 1 m grid, 5 m stronger
        x0m, x1m = math.floor(cx_s - w / 2 / s), math.ceil(cx_s + w / 2 / s)
        y0m, y1m = math.floor(cy_s - h / 2 / s), math.ceil(cy_s + h / 2 / s)
        for gx in range(x0m, x1m + 1):
            u, _ = px(gx, 0)
            dr.line([(u, 0), (u, h)], fill=GRID if gx % 5 else (120, 150, 190, 70), width=SS)
        for gy in range(y0m, y1m + 1):
            _, v = px(0, gy)
            dr.line([(0, v), (w, v)], fill=GRID if gy % 5 else (120, 150, 190, 70), width=SS)
        tr = slam[(slam[:, 0] <= t)][::4]
        if len(tr) > 1:
            dr.line([px(a_, b_) for a_, b_ in tr[:, 1:3]], fill=TRAIL + (200,), width=4 * SS, joint="curve")
        plan = [p_ for p_ in plans if p_[0] <= t]
        goal = [g_ for g_ in goals if g_[0] <= t]
        if plan and goal and plan[-1][0] >= goal[-1][0] - 1.0:
            dr.line([px(a_, b_) for a_, b_ in plan[-1][1]], fill=PLAN + (240,), width=5 * SS, joint="curve")
        if goal:
            gu, gv = px(goal[-1][1], goal[-1][2])
            r = 0.6 * s
            dr.ellipse((gu - r, gv - r, gu + r, gv + r), outline=PLAN + (255,), width=4 * SS)
            dr.line([(gu - r * 0.5, gv), (gu + r * 0.5, gv)], fill=PLAN + (255,), width=3 * SS)
            dr.line([(gu, gv - r * 0.5), (gu, gv + r * 0.5)], fill=PLAN + (255,), width=3 * SS)
        c, s_ = math.cos(yaw), math.sin(yaw)
        foot = [px(x + c * a_ - s_ * b_, y + s_ * a_ + c * b_) for a_, b_ in ((0.5, 0.4), (-0.5, 0.4), (-0.5, -0.4), (0.5, -0.4))]
        dr.polygon(foot, fill=(240, 242, 245, 235), outline=(5, 10, 18, 255))
        nose = [px(x + c * a_ - s_ * b_, y + s_ * a_ + c * b_) for a_, b_ in ((0.42, 0.0), (0.05, 0.24), (0.05, -0.24))]
        dr.polygon(nose, fill=TRAIL + (255,))
        im.resize((W, H), Image.LANCZOS).save(frames / f"f{k:05d}.png")
    if only or args.chunk != "0/1":
        return
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(args.fps), "-i", str(frames / "f%05d.png"),
                    "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "16", "-movflags", "+faststart",
                    str(args.out / "bev.mp4")], check=True)
    print(args.out / "bev.mp4", n, "frames")


if __name__ == "__main__":
    main()
