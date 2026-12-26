#!/usr/bin/env python3
"""Offline model of the sample_return goal choice, for picking a demo resource field (dev only).

Mirrors astrobot_exploration's MissionPlanner on the parts that decide the path: point samples at 2 Hz on a
0.1 m grid, the 6 m mean-centred gradient, the up-gradient goal staged at max_goal_distance (dropped when it
falls outside the terrain the rover has mapped, ~3.5 m around its track, or near a recent goal), and the
tier-2 expansion from the best samples. Straight-line driving at 0.35 m/s, rocks from natural_scene.json.

  resource_sim.py <natural_scene.json> "x,y,sigma,amp;..." [--goal-dist 3] [--step 2] [--radius 4] [--png out]
"""
import argparse
import json
import math

import numpy as np

HOME = (19.875, 18.133)
RES, ORIGIN, N = 0.1, (HOME[0] - 30.0, HOME[1] - 30.0), 600


def field_fn(centers):
    def raw(x, y):
        return sum(a * np.exp(-0.5 * ((x - cx) ** 2 + (y - cy) ** 2) / s ** 2) for cx, cy, s, a in centers)
    xs = ORIGIN[0] + (np.arange(N) + 0.5) * RES
    gx, gy = np.meshgrid(xs, ORIGIN[1] + (np.arange(N) + 0.5) * RES)
    peak = float(raw(gx, gy).max())
    return lambda x, y: float(np.clip(raw(x, y) / peak, 0, 1)), raw(gx, gy) / peak, gx, gy


def cell(x, y):
    return int((y - ORIGIN[1]) / RES), int((x - ORIGIN[0]) / RES)


def run(scene, centers, goal_dist=3.0, step=2.0, radius=4.0, reach=3.5, speed=0.35, t_max=1200.0):
    f, _, _, _ = field_fn(centers)
    rocks = []
    for o in json.load(open(scene))["objects"]:
        mn, mx = np.array(o["minimum"]), np.array(o["maximum"])
        if mx[2] - mn[2] >= 0.1:
            rocks.append((mn[0] - 0.6, mn[1] - 0.6, mx[0] + 0.6, mx[1] + 0.6))  # inflated footprint

    def unsafe(x, y):
        return any(a <= x <= c and b <= y <= d for a, b, c, d in rocks)

    samples = {}  # cell -> value
    track = [HOME]
    x, y, t = HOME[0], HOME[1], 0.0
    recent = []  # (t, x, y)
    goals, best = [], 0.0

    def drive(gx, gy):
        nonlocal x, y, t, best
        d = math.hypot(gx - x, gy - y)
        n = max(1, int(d / speed * 2))  # 2 Hz samples
        for i in range(1, n + 1):
            px, py = x + (gx - x) * i / n, y + (gy - y) * i / n
            if unsafe(px, py):
                return False
            v = f(px, py)
            samples[cell(px, py)] = v
            best = max(best, v)
            track.append((px, py))
            t += 0.5
            if best >= 0.75:
                x, y = px, py
                return True
        x, y = gx, gy
        return True

    def known(px, py):
        tr = np.array(track[::5])
        return np.min(np.hypot(tr[:, 0] - px, tr[:, 1] - py)) <= reach and not unsafe(px, py)

    def worth(px, py):
        d = math.hypot(px - x, py - y)
        return d >= 0.75 and all(math.hypot(px - a, py - b) > 0.75 for tt, a, b in recent if t - tt < 240)

    def gradient():
        r0, c0 = cell(x, y)
        ks = [(r, c, v) for (r, c), v in samples.items() if abs(r - r0) <= 60 and abs(c - c0) <= 60 and (r, c) != (r0, c0)]
        if len(ks) < 3:
            return None
        a = np.array(ks, float)
        dr, dc, v = a[:, 0] - r0, a[:, 1] - c0, a[:, 2]
        dist = np.hypot(dr, dc)
        gr, gc = np.sum((v - v.mean()) * dr / dist), np.sum((v - v.mean()) * dc / dist)
        n = math.hypot(gr, gc)
        return None if n < 1e-6 else (gc / n, gr / n)

    def score_near(px, py):
        a = np.array([(c, r, v) for (r, c), v in samples.items()], float)
        cx, cy = ORIGIN[0] + (a[:, 0] + 0.5) * RES, ORIGIN[1] + (a[:, 1] + 0.5) * RES
        m = (np.abs(cx - px) <= 4) & (np.abs(cy - py) <= 4)
        if not m.any():
            return 0.0
        d2 = (cx[m] - px) ** 2 + (cy[m] - py) ** 2
        return float(np.max(a[m, 2] * np.exp(-0.5 * d2 / 1.75 ** 2)))

    # reveal goals as in the run: 1.5 m east, then back north-west
    for gx, gy in ((HOME[0] + 1.5, HOME[1]), (HOME[0] + 0.8, HOME[1] + 1.4)):
        drive(gx, gy)
        t += 2.5
    while t < t_max and best < 0.75:
        goal, tier = None, 0
        g = gradient()
        if g:
            px, py = x + g[0] * goal_dist, y + g[1] * goal_dist
            # nearest safe known cell within 1 m of the staged point
            for rr in np.arange(0, 1.01, 0.2):
                for ang in np.linspace(0, 2 * math.pi, 12, endpoint=False) if rr else [0]:
                    qx, qy = px + rr * math.cos(ang), py + rr * math.sin(ang)
                    if known(qx, qy):
                        goal = (qx, qy)
                        break
                if goal:
                    break
            if goal and not worth(*goal):
                goal = None
            tier = 1 if goal else 0
        if not goal and samples:  # tier 2
            top = sorted(samples.items(), key=lambda kv: -kv[1])[:20]
            cand, occupied = [], set()
            for (r, c), v in top:
                sx, sy = ORIGIN[0] + (c + 0.5) * RES, ORIGIN[1] + (r + 0.5) * RES
                bestc = None
                for qx in np.arange(sx - radius, sx + radius + 0.01, 0.3):
                    for qy in np.arange(sy - radius, sy + radius + 0.01, 0.3):
                        st = math.hypot(qx - sx, qy - sy)
                        if st < step or st > radius or cell(qx, qy) in samples or cell(qx, qy) in occupied:
                            continue
                        d = math.hypot(qx - x, qy - y)
                        if d > goal_dist or not worth(qx, qy) or not known(qx, qy):
                            continue
                        s = 25 * score_near(qx, qy) - 0.8 * d
                        if s > 0 and (bestc is None or s > bestc[0]):
                            bestc = (s, qx, qy)
                if bestc:
                    occupied.add(cell(bestc[1], bestc[2]))
                    cand.append(bestc)
            if cand:
                _, gx, gy = max(cand)
                goal, tier = (gx, gy), 2
        if not goal:
            break
        recent.append((t, *goal))
        goals.append((round(t), tier, round(goal[0], 1), round(goal[1], 1), round(f(*goal), 2)))
        drive(*goal)
        t += 2.5
    return dict(found=best >= 0.75, t=t, best=best, goals=goals, track=np.array(track),
                dist=float(np.sum(np.hypot(*np.diff(np.array(track), axis=0).T))))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("scene")
    ap.add_argument("centers")
    ap.add_argument("--goal-dist", type=float, default=3.0)
    ap.add_argument("--step", type=float, default=2.0)
    ap.add_argument("--radius", type=float, default=4.0)
    ap.add_argument("--png")
    a = ap.parse_args()
    centers = [tuple(map(float, c.split(","))) for c in a.centers.split(";")]
    r = run(a.scene, centers, a.goal_dist, a.step, a.radius)
    print(f"found={r['found']} t={r['t']:.0f}s best={r['best']:.2f} goals={len(r['goals'])} dist={r['dist']:.1f}m")
    for g in r["goals"]:
        print("  ", g)
    if a.png:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        _, fld, gx, gy = field_fn(centers)
        fig, ax = plt.subplots(figsize=(7, 7))
        ax.contourf(gx, gy, fld, levels=20, cmap="viridis")
        ax.contour(gx, gy, fld, levels=[0.75], colors="w", linestyles="--")
        for o in json.load(open(a.scene))["objects"]:
            mn, mx = np.array(o["minimum"]), np.array(o["maximum"])
            if mx[2] - mn[2] >= 0.1:
                ax.add_patch(plt.Rectangle(mn[:2], *(mx - mn)[:2], color="k"))
        tr = r["track"]
        ax.plot(tr[:, 0], tr[:, 1], "r-", lw=1.5)
        for g in r["goals"]:
            ax.plot(g[2], g[3], "o", color="orange" if g[1] == 1 else "m", ms=4)
        ax.plot(*HOME, "w*", ms=14)
        ax.set_xlim(HOME[0] - 12, HOME[0] + 12)
        ax.set_ylim(HOME[1] - 6, HOME[1] + 16)
        ax.set_aspect("equal")
        ax.set_title(a.centers + f"  goal {a.goal_dist} m: {'found' if r['found'] else 'NOT found'} "
                     f"{r['t']:.0f}s {r['dist']:.0f}m", fontsize=8)
        plt.savefig(a.png, dpi=70)


if __name__ == "__main__":
    main()
