#!/usr/bin/env python3
"""Chase-camera render of a demo capture (demo_recorder.py output): the SLAM-aligned LiDAR map
growing around the rover, the current scan, the Nav2 plan and the goal, seen from behind and above.

Pure numpy + PIL (no display, no GPU), rendered at 2x and downsampled. Points are splatted with a
size that shrinks with distance, then shaded with eye-dome lighting (EDL) so the terrain reads as
a surface. Obstacles are the points that stand above the local ground in cells the robot's own
terrain costmap marks as costly at that moment (nothing from ground truth).

  render_chase.py runs/media/raw/<capture> --out runs/media/chase_<name> --speed 8 [--chunk i/N]
"""
import argparse
import json
import math
import subprocess
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

W, H, SS = 1920, 1080, 2  # output size, supersampling
BG = np.array([5, 10, 18], np.float32)            # ops-bg-map
GROUND_LO = np.array([34, 86, 98], np.float32)    # low ground: deep teal
GROUND_HI = np.array([128, 236, 226], np.float32)  # raised ground: ops-accent family
ROCK = np.array([255, 70, 140], np.float32)       # obstacles: hot pink, well apart from the teal ground
ROCK_TOP = np.array([255, 196, 224], np.float32)  # obstacle tops, lighter
SCAN = np.array([214, 255, 248], np.float32)      # the current scan
TRAIL = (94, 234, 212)
PLAN = (232, 121, 249)                            # ops-magenta: intent


def load(cap):
    ev = [json.loads(ln) for ln in (cap / "events.jsonl").read_text().splitlines() if ln.strip()]
    slam = np.array([(e["t"], e["x"], e["y"], e["z"], e["yaw"]) for e in ev if e["kind"] == "slam"])
    plans = [(e["t"], np.array(e["pts"])) for e in ev if e["kind"] == "plan" and e["pts"]]
    goals = [(e["t"], e["x"], e["y"]) for e in ev if e["kind"] == "goal"]
    scans = sorted((int(p.stem) * 1e-9, p) for p in (cap / "points").glob("*.npy"))
    costmaps = sorted((int(p.stem) * 1e-9, p) for p in (cap / "costmap").glob("*.npz"))
    return slam, plans, goals, scans, costmaps


def build_map(scans, voxel, cache, bin_s=15.0):
    """All scans merged into a voxel map with one entry per voxel per bin_s-second bin (the time it
    was first seen in that bin). Sorted by time, so a time window is a slice; old bins are dropped
    by the window, which keeps revisited ground free of drifted ghosts."""
    if cache.exists():
        d = np.load(cache)
        return d["P"], d["t"], d["above"]
    pts, ts = [], []
    for t, p in scans:
        a = np.load(p).astype(np.float32)
        pts.append(a)
        ts.append(np.full(len(a), t, np.float64))
    P, T = np.concatenate(pts), np.concatenate(ts)
    keys = np.floor(P / voxel).astype(np.int64)
    k = (keys[:, 0] + 2 ** 17) * 2 ** 36 + (keys[:, 1] + 2 ** 17) * 2 ** 18 + (keys[:, 2] + 2 ** 17)
    k = k * 64 + np.floor(T / bin_s).astype(np.int64) % 64  # voxel and time bin
    _, first = np.unique(k, return_index=True)  # P is in scan order, so the first index is the first sighting
    P, T = P[first], T[first]
    order = np.argsort(T, kind="stable")
    P, T = P[order], T[order]
    # height above the local ground, per time bin (so drifted copies of the ground from other bins
    # don't count): lowest point among the 3x3 neighbouring 0.4 m columns of the same bin
    B = np.floor(T / bin_s).astype(np.int64)
    cx = np.floor(P[:, 0] / 0.4).astype(np.int64) + 2 ** 15
    cy = np.floor(P[:, 1] / 0.4).astype(np.int64) + 2 ** 15
    col = (B * 2 ** 16 + cx) * 2 ** 16 + cy
    uniq, inv = np.unique(col, return_inverse=True)
    srt = np.lexsort((P[:, 2], inv))
    firsts = np.r_[True, inv[srt][1:] != inv[srt][:-1]]
    lowest = np.empty(len(uniq), np.float32)
    lowest[inv[srt][firsts]] = P[srt][firsts, 2]
    ground = lowest[inv].copy()
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            if dx == 0 and dy == 0:
                continue
            q = (B * 2 ** 16 + cx + dx) * 2 ** 16 + cy + dy
            j = np.searchsorted(uniq, q)
            j = np.minimum(j, len(uniq) - 1)
            hit = uniq[j] == q
            ground[hit] = np.minimum(ground[hit], lowest[j[hit]])
    above = (P[:, 2] - ground).astype(np.float32)
    np.savez(cache, P=P, t=T, above=above)
    return P, T, above


def first_occupied(costmaps, P, cache, res=0.1, level=99):
    """World grid (res) holding the first sim time the costmap marked each cell occupied (inf if never),
    dilated by one cell so rock edges count."""
    if cache.exists():
        d = np.load(cache)
        return d["first"], float(d["x0"]), float(d["y0"])
    x0, y0 = float(P[:, 0].min()) - 1.0, float(P[:, 1].min()) - 1.0
    nx = int((P[:, 0].max() - x0) / res) + 2
    ny = int((P[:, 1].max() - y0) / res) + 2
    first = np.full((ny, nx), np.inf, np.float32)
    for t, path in costmaps:
        with np.load(path) as d:
            g, r, ox, oy = d["data"], float(d["res"]), float(d["ox"]), float(d["oy"])
        iy, ix = np.nonzero(g >= level)
        wx = np.floor((ox + (ix + 0.5) * r - x0) / res).astype(np.int64)
        wy = np.floor((oy + (iy + 0.5) * r - y0) / res).astype(np.int64)
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                ax, ay = wx + dx, wy + dy
                ok = (ax >= 0) & (ay >= 0) & (ax < nx) & (ay < ny)
                cur = first[ay[ok], ax[ok]]
                first[ay[ok], ax[ok]] = np.minimum(cur, t)
    np.savez(cache, first=first, x0=x0, y0=y0)
    return first, x0, y0


def look_at(eye, target, up=np.array([0.0, 0.0, 1.0])):
    f = target - eye
    f /= np.linalg.norm(f)
    r = np.cross(f, up)
    r /= np.linalg.norm(r)
    u = np.cross(r, f)
    return np.stack([r, u, -f])  # rows: camera x, y, z (looking down -z)


class Camera:
    def __init__(self, fov_deg=56.0):
        self.w, self.h = W * SS, H * SS
        self.f = 0.5 * self.w / math.tan(math.radians(fov_deg) / 2)

    def set(self, eye, target):
        self.eye, self.R = eye, look_at(eye, target)

    def project(self, xyz):
        c = (xyz - self.eye) @ self.R.T
        z = -c[:, 2]
        ok = z > 0.3
        zz = np.where(ok, z, 1)
        u = self.w / 2 + self.f * c[:, 0] / zz
        v = self.h / 2 - self.f * c[:, 1] / zz
        ok &= (u > -8) & (u < self.w + 8) & (v > -8) & (v < self.h + 8)
        return u, v, z, ok


def splat(img, depth, u, v, z, colours, size_px):
    """Z-buffered square splats; size_px per point (1..6 render pixels)."""
    h, w = depth.shape
    idx_all, z_all, c_all = [], [], []
    ui, vi = np.round(u).astype(np.int64), np.round(v).astype(np.int64)
    for s in np.unique(size_px):
        m = size_px == s
        if not m.any():
            continue
        o = -(s // 2)
        for du in range(s):
            for dv in range(s):
                uu, vv = ui[m] + o + du, vi[m] + o + dv
                ok = (uu >= 0) & (uu < w) & (vv >= 0) & (vv < h)
                idx_all.append(vv[ok] * w + uu[ok])
                z_all.append(z[m][ok])
                c_all.append(np.nonzero(m)[0][ok])
    if not idx_all:
        return
    idx, zz, ci = np.concatenate(idx_all), np.concatenate(z_all), np.concatenate(c_all)
    order = np.lexsort((zz, idx))
    idx, zz, ci = idx[order], zz[order], ci[order]
    first = np.r_[True, idx[1:] != idx[:-1]]
    idx, zz, ci = idx[first], zz[first], ci[first]
    fd, fi = depth.reshape(-1), img.reshape(-1, 3)
    closer = zz < fd[idx]
    fd[idx[closer]] = zz[closer]
    fi[idx[closer]] = colours[ci[closer]]


def edl(img, depth, radius, strength):
    """Eye-dome lighting: darken pixels whose neighbours are closer (edges and slopes)."""
    fin = np.isfinite(depth)
    logd = np.where(fin, np.log(np.where(fin, depth, 1.0)), 50.0)
    acc = np.zeros_like(logd)
    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, -1), (1, -1), (-1, 1)):
        n = np.roll(np.roll(logd, dy * radius, 0), dx * radius, 1)
        acc += np.maximum(0.0, logd - n)
    shade = np.exp(-strength * acc / 8.0)
    out = BG + (img - BG) * shade[..., None]
    img[fin] = out[fin]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("capture", type=Path)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--speed", type=float, default=8.0, help="sim seconds per video second")
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--start", type=float, default=None, help="sim time to start (default: first goal - 3 s)")
    ap.add_argument("--end", type=float, default=None)
    ap.add_argument("--voxel", type=float, default=0.04)
    ap.add_argument("--back", type=float, default=8.0)
    ap.add_argument("--height", type=float, default=3.6)
    ap.add_argument("--edl", type=float, default=9.0)
    ap.add_argument("--frames", default="", help="only these frame numbers, e.g. 0,300,600 (previews)")
    ap.add_argument("--chunk", default="0/1", help="i/N: render every frame k with k*N//n == i (parallel runs)")
    ap.add_argument("--size", default="", help="WxH output (stills), default 1920x1080")
    ap.add_argument("--window", type=float, default=60.0, help="seconds of scans kept in the map (0: all)")
    ap.add_argument("--force", action="store_true", help="re-render frames that exist")
    ap.add_argument("--fov", type=float, default=56.0, help="horizontal field of view, degrees")
    args = ap.parse_args()
    global W, H
    if args.size:
        W, H = (int(v) for v in args.size.split("x"))
    slam, plans, goals, scans, costmaps = load(args.capture)
    args.out.mkdir(parents=True, exist_ok=True)
    P, PT, above = build_map(scans, args.voxel, args.out / "map_cache.npz")
    occ, occ_x0, occ_y0 = first_occupied(costmaps, P, args.out / "occ_cache.npz")
    t0 = args.start if args.start is not None else (goals[0][0] - 3.0 if goals else slam[0, 0])
    t1 = args.end if args.end is not None else slam[-1, 0]
    frames = args.out / "frames"
    frames.mkdir(parents=True, exist_ok=True)
    cam = Camera(args.fov)
    n = int((t1 - t0) * args.fps / args.speed)
    only = {int(v) for v in args.frames.split(",") if v}
    ci_, cn_ = (int(v) for v in args.chunk.split("/"))
    scan_t = np.array([s[0] for s in scans])
    yaw_s = None
    for k in range(n):
        t = t0 + k * args.speed / args.fps
        j = min(np.searchsorted(slam[:, 0], t), len(slam) - 1)
        _, x, y, z, yaw = slam[j]
        if yaw_s is None:
            yaw_s = yaw
        dy = math.atan2(math.sin(yaw - yaw_s), math.cos(yaw - yaw_s))
        yaw_s += 0.06 * dy  # smooth the chase heading (every frame, so chunks agree)
        if (only and k not in only) or (not only and k * cn_ // n != ci_) or (not args.force and (frames / f"f{k:05d}.png").exists()):
            continue
        fwd = np.array([math.cos(yaw_s), math.sin(yaw_s), 0.0])
        rover = np.array([x, y, z])
        cam.set(rover - args.back * fwd + np.array([0, 0, args.height]), rover + 3.0 * fwd)
        img = np.tile(BG, (cam.h, cam.w, 1))
        depth = np.full((cam.h, cam.w), np.inf, np.float32)
        m = np.searchsorted(PT, t, side="right")
        m0 = np.searchsorted(PT, t - args.window) if args.window > 0 else 0
        Q, qa = P[m0:m], above[m0:m]
        if m:
            u, v, d, ok = cam.project(Q)
            Q, qa, u, v, d = Q[ok], qa[ok], u[ok], v[ok], d[ok]
            g = np.clip((Q[:, 2] - z + 0.5) / 0.7, 0, 1)[:, None]
            col = GROUND_LO * (1 - g) + GROUND_HI * g
            ix = np.floor((Q[:, 0] - occ_x0) / 0.1).astype(np.int64)
            iy = np.floor((Q[:, 1] - occ_y0) / 0.1).astype(np.int64)
            inb = (ix >= 0) & (iy >= 0) & (ix < occ.shape[1]) & (iy < occ.shape[0])
            known = np.zeros(len(Q), bool)
            known[inb] = occ[iy[inb], ix[inb]] <= t  # the robot has marked this cell occupied by now
            rock = (np.clip((qa - 0.15) / 0.07, 0, 1) * known).astype(np.float32)
            top = np.clip((qa - 0.25) / 0.35, 0, 1)[:, None]
            rcol = ROCK * (1 - top) + ROCK_TOP * top
            col = col * (1 - rock[:, None]) + rcol * rock[:, None]
            fade = np.clip(1.0 - (d - 12.0) / 50.0, 0.5, 1.0)[:, None]  # distance fog
            col = BG + (col - BG) * fade
            size = np.clip(np.round(16.0 * SS / np.maximum(d, 1.0)), 2, 4 * SS).astype(np.int64)
            size[rock > 0.5] += SS  # obstacles heavier
            splat(img, depth, u, v, d, col, size)
        si = np.searchsorted(scan_t, t, side="right") - 1
        if si >= 0 and t - scan_t[si] < 0.5:
            cur = np.load(scans[si][1]).astype(np.float32)
            u, v, d, ok = cam.project(cur)
            size = np.clip(np.round(7.0 * SS / np.maximum(d[ok], 1.0)), 2, 2 * SS).astype(np.int64)
            splat(img, depth, u[ok], v[ok], d[ok], np.tile(SCAN, (int(ok.sum()), 1)), size)
        edl(img, depth, SS, args.edl)
        im = Image.fromarray(img.clip(0, 255).astype(np.uint8))
        dr = ImageDraw.Draw(im, "RGBA")

        def to_px(pts3):
            u, v, d, ok = cam.project(np.asarray(pts3, np.float32))
            return [(a, b) for a, b, o in zip(u, v, d > 0.3) if o]
        tr = slam[(slam[:, 0] <= t) & (slam[:, 0] >= t - 120)][::4]
        if len(tr) > 1:
            dr.line(to_px(np.column_stack([tr[:, 1], tr[:, 2], tr[:, 3] - 0.25])), fill=TRAIL + (170,),
                    width=int(4 * SS), joint="curve")
        plan = [p for p in plans if p[0] <= t]
        goal = [gg for gg in goals if gg[0] <= t]
        if plan and goal and plan[-1][0] >= goal[-1][0] - 1.0:
            pts = plan[-1][1]
            gz = np.full(len(pts), z - 0.2)
            dr.line(to_px(np.column_stack([pts, gz])), fill=PLAN + (235,), width=int(5 * SS), joint="curve")
        if goal:
            gx, gy = goal[-1][1], goal[-1][2]
            ring = [(gx + 0.6 * math.cos(a), gy + 0.6 * math.sin(a), z - 0.2) for a in np.linspace(0, 2 * math.pi, 48)]
            dr.line(to_px(ring), fill=PLAN + (255,), width=int(5 * SS), joint="curve")
            dr.line(to_px([(gx, gy, z - 0.2), (gx, gy, z + 1.6)]), fill=PLAN + (255,), width=int(4 * SS))
        c, s_ = math.cos(yaw), math.sin(yaw)

        def box(cx, cy, hl, hw, z0, z1, side, top):
            cs = [(cx + c * a - s_ * b, cy + s_ * a + c * b) for a, b in ((hl, hw), (-hl, hw), (-hl, -hw), (hl, -hw))]
            out = []
            for i in range(4):
                a, b = cs[i], cs[(i + 1) % 4]
                quad = [(a[0], a[1], z0), (b[0], b[1], z0), (b[0], b[1], z1), (a[0], a[1], z1)]
                out.append((np.linalg.norm(np.mean(np.array(quad), axis=0) - cam.eye), quad, side))
            out.append((np.linalg.norm(np.array([cx, cy, z1]) - cam.eye) - 0.01, [(a, b, z1) for a, b in cs], top))
            return out
        zg = z - 0.30
        faces = []
        for wa, wb in ((0.36, 0.33), (-0.36, 0.33), (0.36, -0.33), (-0.36, -0.33)):
            faces += box(x + c * wa - s_ * wb, y + s_ * wa + c * wb, 0.13, 0.06, zg, zg + 0.24,
                         (32, 38, 48, 255), (52, 60, 72, 255))
        faces += box(x, y, 0.42, 0.26, zg + 0.14, zg + 0.36, (88, 100, 118, 255), (240, 242, 245, 255))
        faces += box(x + c * 0.30, y + s_ * 0.30, 0.05, 0.05, zg + 0.36, zg + 0.62, (88, 100, 118, 255),
                     (94, 234, 212, 255))  # LiDAR mast
        faces.sort(key=lambda f: -f[0])
        for _, quad, colr in faces:
            q = to_px(quad)
            if len(q) == 4:
                dr.polygon(q, fill=colr, outline=(14, 20, 28, 255))
        im = im.resize((W, H), Image.LANCZOS)
        im.save(frames / f"f{k:05d}.png")
    if only or args.chunk != "0/1":
        print(f"chunk {args.chunk} done")
        return
    mp4 = args.out / "chase.mp4"
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(args.fps), "-i", str(frames / "f%05d.png"),
                    "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "16", "-movflags", "+faststart", str(mp4)],
                   check=True)
    print(mp4, f"{n} frames")


if __name__ == "__main__":
    main()
