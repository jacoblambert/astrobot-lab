#!/usr/bin/env python3
"""Launch figures from gate runs: trajectory maps (I4) and gate result panels (I3).

Writes SVG (Open Space Systems tokens; fonts from Google Fonts when opened in a browser).
render_png.sh turns them into PNG with headless Chrome. Numbers come from each run's
result.json only.

  research/tools/media/render_run_figures.py --out docs/media
"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "astrobot-lab/src/astrobot_eval"))
from astrobot_eval.contacts import HAZARD_HEIGHTS, Scene  # noqa: E402

HOME_XY = np.array([-20.0, -20.0])  # astrobot_bringup/config/sim.yaml: map = world - home
BASE_FROM_IMU = (0.264, 0.017, math.pi)  # config/robot.yaml (x, y, yaw)
GATES = {  # (mission, seed) -> run directory under runs/
    ("explore_radius", 42): "20261121-124029-seed42-explore_radius",
    ("explore_radius", 411): "20261121-131431-seed411-explore_radius",
    ("explore_radius", 7): "20261121-140316-seed7-explore_radius",
    ("sample_return", 42): "20261121-144643-seed42-sample_return",
    ("sample_return", 411): "20261121-145921-seed411-sample_return",
    ("sample_return", 7): "20261121-151845-seed7-sample_return",
}

T = dict(  # design-system tokens used here
    ground="#0d0f17", panel="#1d212b", ivory="#f5f5f5", muted="#a1a1aa", body="#e4e4e7",
    cyan="#3cceec", teal="#2ab289", gold="#fabd2e", hairline="#ffffff1a", cyan_line="#3cceec26",
    trail="#5eead4", gt="#fbbf24", rock="#f472b6", plan="#e879f9", candidate="#93c5fd",
)
FONTS = ("@import url('https://fonts.googleapis.com/css2?family=Inter:wght@400;500;600"
         "&amp;family=JetBrains+Mono:wght@500&amp;family=Space+Grotesk:wght@600;700&amp;display=swap');")
SANS = "Inter, system-ui, sans-serif"
MONO = "'JetBrains Mono', ui-monospace, monospace"


def load_tum(path):
    return np.loadtxt(path, usecols=range(8), ndmin=2)


def yaw(q):
    qx, qy, qz, qw = q
    return math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))


def slam_base_xy(tum):
    """GLIM pose_corrected is the IMU frame: base = imu * inv(base_from_imu)."""
    bx, by, byaw = BASE_FROM_IMU
    out = []
    for row in tum:
        yb = yaw(row[4:8]) - byaw
        c, s = math.cos(yb), math.sin(yb)
        out.append((row[1] - (c * bx - s * by), row[2] - (s * bx + c * by)))
    return np.array(out)


def thin(xy, step=0.1):
    """Keep a point per `step` metres of travel."""
    keep = [xy[0]]
    for p in xy[1:]:
        if np.hypot(*(p - keep[-1])) >= step:
            keep.append(p)
    return np.array(keep)


def svg_open(w, h):
    return [f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}">',
            f"<style>{FONTS}</style>",
            f'<rect width="{w}" height="{h}" fill="{T["ground"]}"/>']


def text(x, y, s, size=14, fill=None, family=SANS, weight=400, anchor="start", spacing=None, extra=""):
    ls = f' letter-spacing="{spacing}"' if spacing else ""
    return (f'<text x="{x:.1f}" y="{y:.1f}" font-family="{family}" font-size="{size}" '
            f'font-weight="{weight}" fill="{fill or T["body"]}" text-anchor="{anchor}"{ls}{extra}>{s}</text>')


def trajectory_map(run, out, title, size=1080, half_extent=12.0):
    """GT and SLAM paths over GT rock footprints, goals and home (map frame); explore_radius adds
    its mission disc, sample_return its best sample and a view fitted to the path."""
    result = json.loads((run / "result.json").read_text())
    ev = json.loads((run / "eval.json").read_text())
    status = ev["latest_status"]
    home = np.array([status["home_x"], status["home_y"]])
    radius = status.get("home_radius_m", 8.0)
    gt = thin(load_tum(run / "record/gt_base.tum")[:, 1:3] - HOME_XY)
    slam = thin(slam_base_xy(load_tum(run / "record/slam_corrected.tum")))
    scene = Scene(run / "sim", home_xyz=(*HOME_XY, 0.0))
    goals = np.array([(g["x"], g["y"]) for g in ev.get("selected_goals", [])]).reshape(-1, 2)
    explore = result["mission"] == "explore_radius"
    sample = None
    if not explore and ev.get("top_resource_cells"):  # world frame
        best = ev["top_resource_cells"][0]
        sample = np.array([best["x"], best["y"]]) - HOME_XY

    centre = home.copy()
    if not explore:  # fit the view to the path, with room around it
        lo, hi = gt.min(axis=0), gt.max(axis=0)
        centre = (lo + hi) / 2
        half_extent = max(4.0, 0.5 * float((hi - lo).max()) + 2.0)
    margin = 70
    scale = (size - 2 * margin) / (2 * half_extent)

    def px(p):
        return (margin + (p[0] - centre[0] + half_extent) * scale,
                margin + (centre[1] + half_extent - p[1]) * scale)

    def path(xy, **attrs):
        pts = " ".join(f"{a:.1f},{b:.1f}" for a, b in (px(p) for p in xy))
        a = " ".join(f'{k.replace("_", "-")}="{v}"' for k, v in attrs.items())
        return f'<polyline points="{pts}" fill="none" {a}/>'

    s = svg_open(size, size + 40)
    s.append(f'<clipPath id="c"><rect x="{margin}" y="{margin}" width="{size - 2 * margin}" '
             f'height="{size - 2 * margin}" rx="12"/></clipPath>')
    s.append(f'<rect x="{margin}" y="{margin}" width="{size - 2 * margin}" height="{size - 2 * margin}" '
             f'rx="12" fill="#050a12" stroke="{T["hairline"]}"/>')
    s.append('<g clip-path="url(#c)">')
    for g in range(-int(half_extent), int(half_extent) + 1, 2):  # 2 m mission grid
        x0, _ = px(centre + (g, 0))
        _, y0 = px(centre + (0, g))
        s.append(f'<line x1="{x0:.1f}" y1="{margin}" x2="{x0:.1f}" y2="{size - margin}" stroke="#ffffff0d"/>')
        s.append(f'<line x1="{margin}" y1="{y0:.1f}" x2="{size - margin}" y2="{y0:.1f}" stroke="#ffffff0d"/>')
    cx, cy = px(home)
    if explore:
        s.append(f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="{radius * scale:.1f}" fill="#3cceec0d" '
                 f'stroke="{T["cyan"]}" stroke-opacity="0.5" stroke-dasharray="6 6"/>')
    for o in scene.objects:
        core = o["core"]
        if np.abs(core.mean(axis=0) - centre).max() > half_extent + 2:
            continue
        hazard = o["height"] >= HAZARD_HEIGHTS[0]
        pts = " ".join(f"{a:.1f},{b:.1f}" for a, b in (px(p) for p in core))
        s.append(f'<polygon points="{pts}" fill="{T["rock"]}" fill-opacity="{0.28 if hazard else 0.10}" '
                 f'stroke="{T["rock"]}" stroke-opacity="{0.95 if hazard else 0.3}" stroke-width="1.2"/>')
    s.append(path(gt, stroke=T["gt"], stroke_width=2, stroke_opacity=0.9, stroke_dasharray="1 4",
                  stroke_linecap="round"))
    s.append(path(slam, stroke=T["trail"], stroke_width=2.5, stroke_opacity=0.9, stroke_linejoin="round"))
    for g in goals:
        gx, gy = px(g)
        s.append(f'<circle cx="{gx:.1f}" cy="{gy:.1f}" r="4.5" fill="none" stroke="{T["plan"]}" stroke-width="2"/>')
    s.append(f'<rect x="{cx - 7:.1f}" y="{cy - 7:.1f}" width="14" height="14" fill="{T["ivory"]}" '
             f'transform="rotate(45 {cx:.1f} {cy:.1f})"/>')
    if sample is not None:
        bx, by = px(sample)
        s.append(f'<circle cx="{bx:.1f}" cy="{by:.1f}" r="16" fill="none" stroke="{T["trail"]}" stroke-width="2"/>')
        s.append(f'<circle cx="{bx:.1f}" cy="{by:.1f}" r="4" fill="{T["trail"]}"/>')
        s.append(text(bx - 26, by + 5, f'best sample {result["verdict"]["metrics"]["best_sample"]:.3f}', 14,
                      T["ivory"], MONO, 500, "end"))
    s.append("</g>")

    m = result["verdict"]["metrics"]
    contacts = result["contacts"]["contacts_by_height"]["ge_0.10"]
    if result["mission"] == "explore_radius":
        headline = f'coverage {m["mission_coverage_fraction"]:.2f}'
    else:
        headline = f'best sample {m["best_sample"]:.3f}'
    s.append(text(margin, 44, title.upper(), 14, T["teal"], spacing="0.25em"))
    s.append(text(size - margin, 44, f'{headline} · home {m["home_dist"]:.2f} m · {contacts} rock contacts',
                  13, T["body"], MONO, 500, "end"))
    # legend
    ly = size - margin + 40
    items = [("line", T["trail"], "SLAM path"), ("dots", T["gt"], "Ground truth path"),
             ("rock", T["rock"], "Rocks (ground truth)"), ("goal", T["plan"], "Goals"),
             ("disc", T["cyan"], f"Mission disc {radius:.0f} m") if explore else
             ("sample", T["trail"], "Best sample (water)"), ("home", T["ivory"], "Home")]
    x = margin
    for kind, col, label in items:
        if kind == "line":
            s.append(f'<line x1="{x}" y1="{ly - 5}" x2="{x + 22}" y2="{ly - 5}" stroke="{col}" stroke-width="2.5"/>')
        elif kind == "dots":
            s.append(f'<line x1="{x}" y1="{ly - 5}" x2="{x + 22}" y2="{ly - 5}" stroke="{col}" stroke-width="2" '
                     'stroke-dasharray="1 4" stroke-linecap="round"/>')
        elif kind == "rock":
            s.append(f'<rect x="{x + 4}" y="{ly - 12}" width="14" height="14" rx="5" fill="{col}" '
                     f'fill-opacity="0.28" stroke="{col}"/>')
        elif kind == "goal":
            s.append(f'<circle cx="{x + 11}" cy="{ly - 5}" r="5" fill="none" stroke="{col}" stroke-width="2"/>')
        elif kind == "sample":
            s.append(f'<circle cx="{x + 11}" cy="{ly - 5}" r="7" fill="none" stroke="{col}" stroke-width="2"/>')
            s.append(f'<circle cx="{x + 11}" cy="{ly - 5}" r="2.5" fill="{col}"/>')
        elif kind == "disc":
            s.append(f'<circle cx="{x + 11}" cy="{ly - 5}" r="7" fill="none" stroke="{col}" '
                     'stroke-dasharray="3 3"/>')
        else:
            s.append(f'<rect x="{x + 6}" y="{ly - 10}" width="10" height="10" fill="{col}" '
                     f'transform="rotate(45 {x + 11} {ly - 5})"/>')
        s.append(text(x + 30, ly, label, 13, T["muted"]))
        x += 30 + 8.0 * len(label) + 28
    # scale bar (2 m), inside the map's bottom-right corner
    bx1, by = size - margin - 20, size - margin - 22
    s.append(f'<line x1="{bx1 - 2 * scale:.1f}" y1="{by}" x2="{bx1}" y2="{by}" stroke="{T["body"]}" '
             'stroke-width="2"/>')
    s.append(text(bx1, by - 8, "2 m", 12, T["body"], MONO, 500, "end"))
    s.append(text(margin, ly + 34, "SIMULATION · OMNILRS LUNAR YARD · SEED "
                  f'{result["seed"]} · {result["mission"].upper()}', 10, "#a1a1aa", spacing="0.18em"))
    s.append("</svg>")
    out.write_text("\n".join(s))


def gate_panels(runs_root, out, w=1600, h=500):
    """Stat tiles per gate metric; below each, one row per seed placed against the gate line."""
    res = {k: json.loads((runs_root / d / "result.json").read_text()) for k, d in GATES.items()}
    passed = sum(r["verdict"]["pass"] for r in res.values())
    seeds = (42, 411, 7)

    def metric(mission, key):
        return {sd: res[(mission, sd)]["verdict"]["metrics"][key] for sd in seeds}

    contacts = sum(r["contacts"]["contacts_by_height"]["ge_0.10"] for r in res.values())
    home_e, home_s = metric("explore_radius", "home_dist"), metric("sample_return", "home_dist")
    panels = [  # label, scope, {seed: [values]}, gate, op, axis range, format
        ("COVERAGE", "explore_radius · share of an 8 m disc visited",
         {sd: [v] for sd, v in metric("explore_radius", "mission_coverage_fraction").items()},
         0.70, "\u2265", (0.60, 0.90), "{:.2f}"),
        ("BEST SAMPLE", "sample_return · resource signal at the sample",
         {sd: [v] for sd, v in metric("sample_return", "best_sample").items()},
         0.75, "\u2265", (0.74, 0.76), "{:.3f}"),
        ("RETURN HOME", "both missions · distance from home at the end",
         {sd: [home_e[sd], home_s[sd]] for sd in seeds}, 1.0, "\u2264", (0.0, 1.2), "{:.2f}"),
    ]
    s = svg_open(w, h)
    s.append(text(48, 56, f"{passed} / 6 MISSION GATES PASSED", 14, T["teal"], spacing="0.25em"))
    s.append(text(w - 48, 56, "SEEDS 42 · 411 · 7 · SCORED AGAINST SIMULATOR GROUND TRUTH", 11, T["muted"],
                  anchor="end", spacing="0.18em"))
    gap, top = 16, 88
    pw = (w - 96 - 3 * gap) / 4
    ph = h - top - 32

    def tile(i, label, big, unit, scope):
        x0 = 48 + i * (pw + gap)
        s.append(f'<rect x="{x0:.1f}" y="{top}" width="{pw:.1f}" height="{ph}" rx="12" '
                 f'fill="{T["panel"]}" fill-opacity="0.55" stroke="{T["cyan_line"]}"/>')
        s.append(text(x0 + 24, top + 40, label, 13, T["muted"], spacing="0.18em"))
        s.append(text(x0 + 24, top + 108, big + (f'<tspan font-size="24" fill="{T["muted"]}"> {unit}</tspan>'
                                                 if unit else ""), 48, T["ivory"], SANS, 600))
        s.append(text(x0 + 24, top + 140, scope, 14, T["muted"]))
        return x0

    for i, (label, scope, rows, gate, op, (lo, hi), fmt) in enumerate(panels):
        vals = [v for vs in rows.values() for v in vs]
        unit = "m" if label == "RETURN HOME" else ""
        x0 = tile(i, label, f"{fmt.format(min(vals))}\u2013{fmt.format(max(vals))}", unit, scope)
        sx0, sx1 = x0 + 64, x0 + pw - 28

        def sx(v):
            return sx0 + (v - lo) / (hi - lo) * (sx1 - sx0)
        y_rows = [top + 212 + 40 * j for j in range(len(seeds))]
        gx = sx(gate)
        s.append(f'<rect x="{sx0:.1f}" y="{y_rows[0] - 16}" width="{gx - sx0:.1f}" height="{y_rows[-1] - y_rows[0] + 32}" '
                 'fill="#ffffff08"/>' if op == "\u2265" else
                 f'<rect x="{gx:.1f}" y="{y_rows[0] - 16}" width="{sx1 - gx:.1f}" height="{y_rows[-1] - y_rows[0] + 32}" '
                 'fill="#ffffff08"/>')
        s.append(f'<line x1="{gx:.1f}" y1="{y_rows[0] - 22}" x2="{gx:.1f}" y2="{y_rows[-1] + 22}" '
                 f'stroke="{T["gold"]}" stroke-width="2" stroke-dasharray="4 4"/>')
        s.append(text(gx, y_rows[0] - 30, f"gate {op} {fmt.format(gate)}{' m' if unit else ''}", 12,
                      T["body"], MONO, 500, "middle"))
        for j, sd in enumerate(seeds):
            y = y_rows[j]
            s.append(text(x0 + 24, y + 4, f"{sd}", 12, T["muted"], MONO, 500))
            s.append(f'<line x1="{sx0:.1f}" y1="{y}" x2="{sx1:.1f}" y2="{y}" stroke="{T["hairline"]}"/>')
            for k, v in enumerate(rows[sd]):
                fill = T["cyan"] if k == 0 else T["ground"]
                s.append(f'<circle cx="{sx(v):.1f}" cy="{y}" r="6.5" fill="{fill}" stroke="{T["cyan"]}" '
                         'stroke-width="2"/>')
        s.append(text(sx0, y_rows[-1] + 28, fmt.format(lo), 11, T["muted"], MONO, 500))
        s.append(text(sx1, y_rows[-1] + 28, fmt.format(hi), 11, T["muted"], MONO, 500, "end"))
        if label == "RETURN HOME":
            ly = y_rows[-1] + 48
            s.append(f'<circle cx="{sx0 + 6:.1f}" cy="{ly - 4}" r="5" fill="{T["cyan"]}"/>')
            s.append(text(sx0 + 18, ly, "explore_radius", 12, T["muted"]))
            s.append(f'<circle cx="{sx0 + 136:.1f}" cy="{ly - 4}" r="5" fill="{T["ground"]}" '
                     f'stroke="{T["cyan"]}" stroke-width="2"/>')
            s.append(text(sx0 + 148, ly, "sample_return", 12, T["muted"]))
    x0 = tile(3, "ROCK CONTACTS", str(contacts), "", "all 6 runs · rocks 0.10 m and higher")
    s.append(text(x0 + 24, top + 220, "Scored on the physical body (0.99 \u00d7 0.67 m)", 14, T["body"]))
    s.append(text(x0 + 24, top + 246, "against every ground-truth rock", 14, T["body"]))
    s.append(text(x0 + 24, top + 272, "at 60 Hz over the whole mission.", 14, T["body"]))
    s.append("</svg>")
    out.write_text("\n".join(s))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--runs", type=Path, default=REPO / "runs")
    ap.add_argument("--out", type=Path, default=REPO / "docs/media")
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    gate_panels(args.runs, args.out / "gate_results.svg")
    trajectory_map(args.runs / GATES[("explore_radius", 42)], args.out / "trajectory_explore_seed42.svg",
                   "Explore radius")
    trajectory_map(args.runs / GATES[("sample_return", 42)], args.out / "trajectory_sample_seed42.svg",
                   "Sample return")
    print("wrote", *sorted(p.name for p in args.out.glob("*.svg")))


if __name__ == "__main__":
    main()
