#!/usr/bin/env python3
"""V3: animated replay of a gate run from its records (no simulator).

Writes a self-contained HTML page that draws the run at the sim time given in its URL hash
(#t=<seconds>), then screenshots it frame by frame with headless Chrome and encodes an MP4 and a
README GIF with ffmpeg. Coverage cells follow the mission manager's grid (2 m cells inside the
mission disc, a cell counts once the SLAM pose is mission_visit_margin_m inside it); the coverage
number is the manager's own, from its events.

  research/tools/media/render_replay.py runs/<gate run> --out runs/media/replay_explore_seed42
"""
import argparse
import json
import math
import shutil
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from render_run_figures import FONTS, HOME_XY, T, Scene, load_tum, slam_base_xy, yaw  # noqa: I100

W, H = 1920, 1080
MAP = dict(x=60, y=40, size=1000)
BODY = (0.495, 0.335)


def build(run, half_extent=11.0):
    result = json.loads((run / "result.json").read_text())
    ev = json.loads((run / "eval.json").read_text())
    st = ev["latest_status"]
    home = np.array([st["home_x"], st["home_y"]])
    radius, cell = st.get("home_radius_m", 8.0), st.get("mission_cell_size_m", 2.0)
    margin = 0.15
    scale = MAP["size"] / (2 * half_extent)

    def px(x, y):
        return (round(MAP["x"] + (x - home[0] + half_extent) * scale, 1),
                round(MAP["y"] + (home[1] + half_extent - y) * scale, 1))

    gt = load_tum(run / "record/gt_base.tum")
    slam_raw = load_tum(run / "record/slam_corrected.tum")
    slam = slam_base_xy(slam_raw)
    events = [json.loads(ln) for ln in (run / "record/raw_exploration_events.jsonl").read_text().splitlines()]
    # events carry the eval's wall time (eval_t) and sim time (stamp); trajectories are sim time
    wall = np.array([e["eval_t"] for e in events])
    sim = np.array([e["stamp"] for e in events])
    t0 = float(next(e["stamp"] for e in events if e.get("event") == "goal_sent")) - 8.0
    t_end = float(gt[-1, 0])

    # mission cells, as MissionPlanner::mission_cell
    n = max(1, math.ceil(2 * radius / cell))
    ox, oy = home[0] - 0.5 * n * cell, home[1] - 0.5 * n * cell

    def cell_of(x, y):
        c, r = math.floor((x - ox) / cell), math.floor((y - oy) / cell)
        return (r, c) if 0 <= r < n and 0 <= c < n else None
    in_disc = {(r, c) for r in range(n) for c in range(n)
               if math.hypot(ox + (c + 0.5) * cell - home[0], oy + (r + 0.5) * cell - home[1]) <= radius}
    visited = {}
    for (x, y), t in zip(slam, slam_raw[:, 0]):
        k = cell_of(x, y)
        if k in in_disc and k not in visited and cell_of(x - margin, y - margin) == k == cell_of(x + margin, y + margin):
            visited[k] = float(t)
    cells = []
    for (r, c) in sorted(in_disc):
        x0, y1 = px(ox + c * cell, oy + (r + 1) * cell)
        cells.append(dict(x=x0, y=y1, s=round(cell * scale, 1), t=visited.get((r, c))))

    scene = Scene(run / "sim", home_xyz=(*HOME_XY, 0.0))
    rocks = []
    for o in scene.objects:
        if np.abs(o["core"].mean(axis=0) - home).max() > half_extent + 2:
            continue
        rocks.append(dict(p=" ".join("%.1f,%.1f" % px(*q) for q in o["core"]), hz=o["height"] >= 0.10))

    def track(times, xy, yaws=None, step=0.05):
        out, last = [], None
        for i, (t, (x, y)) in enumerate(zip(times, xy)):
            if last is not None and math.hypot(x - last[0], y - last[1]) < step:
                continue
            last = (x, y)
            row = [round(float(t), 2), *px(x, y)]
            if yaws is not None:
                row.append(round(yaws[i], 3))
            out.append(row)
        return out
    gt_map = gt[:, 1:3] - HOME_XY
    gt_track = track(gt[:, 0], gt_map, [yaw(q) for q in gt[:, 4:8]], step=0.02)
    slam_track = track(slam_raw[:, 0], slam)
    goals = [dict(t=round(float(np.interp(g["t"], wall, sim)), 2), p=px(g["x"], g["y"]))
             for g in ev.get("selected_goals", [])]
    coverage = [(round(e["stamp"], 2), e["mission_coverage"]) for e in events if "mission_coverage" in e]
    coverage.append((round(float(gt[-1, 0]), 2), st["mission_coverage_fraction"]))
    sent = [round(e["stamp"], 2) for e in events if e.get("event") == "goal_sent"]
    hx, hy = px(*home)
    data = dict(t0=t0, t_end=t_end, scale=scale, body=BODY, home=[hx, hy], radius=radius * scale,
                cells=cells, rocks=rocks, gt=gt_track, slam=slam_track, goals=goals, coverage=coverage, sent=sent,
                seed=result["seed"], mission=result["mission"],
                final=dict(coverage=result["verdict"]["metrics"]["mission_coverage_fraction"],
                           home=result["verdict"]["metrics"]["home_dist"],
                           contacts=result["contacts"]["contacts_by_height"]["ge_0.10"]))
    return data


PAGE = """<!doctype html><meta charset="utf-8"><style>{fonts}
html,body{{margin:0;background:{ground}}} svg{{display:block}}
.mono{{font-family:'JetBrains Mono',monospace;font-weight:500;font-variant-numeric:tabular-nums}}
.sans{{font-family:Inter,system-ui,sans-serif}}
</style><svg id="s" xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}"></svg>
<script>
const D = {data};
const C = {colours};
const t = parseFloat((location.hash.match(/t=([0-9.]+)/) || [0, D.t0])[1]);
const el = [];
const add = s => el.push(s);
const M = {map};
add(`<rect width="{W}" height="{H}" fill="${{C.ground}}"/>`);
add(`<clipPath id="c"><rect x="${{M.x}}" y="${{M.y}}" width="${{M.size}}" height="${{M.size}}" rx="12"/></clipPath>`);
add(`<rect x="${{M.x}}" y="${{M.y}}" width="${{M.size}}" height="${{M.size}}" rx="12" fill="#050a12" stroke="${{C.hairline}}"/>`);
add('<g clip-path="url(#c)">');
for (const c of D.cells) {{
  const on = c.t !== null && c.t <= t;
  add(`<rect x="${{c.x}}" y="${{c.y}}" width="${{c.s}}" height="${{c.s}}" fill="${{on ? '#2ab289' : '#ffffff'}}" fill-opacity="${{on ? 0.22 : 0.025}}" stroke="#ffffff14"/>`);
}}
add(`<circle cx="${{D.home[0]}}" cy="${{D.home[1]}}" r="${{D.radius}}" fill="none" stroke="${{C.cyan}}" stroke-opacity="0.5" stroke-dasharray="6 6"/>`);
for (const r of D.rocks) add(`<polygon points="${{r.p}}" fill="${{C.rock}}" fill-opacity="${{r.hz ? 0.28 : 0.1}}" stroke="${{C.rock}}" stroke-opacity="${{r.hz ? 0.95 : 0.3}}" stroke-width="1.2"/>`);
const upto = (arr) => arr.filter(p => p[0] <= t);
const slam = upto(D.slam);
if (slam.length > 1) add(`<polyline points="${{slam.map(p => p[1] + ',' + p[2]).join(' ')}}" fill="none" stroke="${{C.trail}}" stroke-width="2.5" stroke-opacity="0.9" stroke-linejoin="round"/>`);
const goals = D.goals.filter(g => g.t <= t);
goals.forEach((g, i) => {{
  const cur = i === goals.length - 1;
  add(`<circle cx="${{g.p[0]}}" cy="${{g.p[1]}}" r="${{cur ? 7 : 4.5}}" fill="${{cur ? C.plan : 'none'}}" fill-opacity="${{cur ? 0.35 : 0}}" stroke="${{C.plan}}" stroke-opacity="${{cur ? 1 : 0.45}}" stroke-width="2"/>`);
}});
add(`<rect x="${{D.home[0] - 7}}" y="${{D.home[1] - 7}}" width="14" height="14" fill="${{C.ivory}}" transform="rotate(45 ${{D.home[0]}} ${{D.home[1]}})"/>`);
const g = upto(D.gt); const p = g.length ? g[g.length - 1] : D.gt[0];
const [hl, hw] = D.body.map(v => v * D.scale);
add(`<g transform="translate(${{p[1]}} ${{p[2]}}) rotate(${{-p[3] * 180 / Math.PI}})"><rect x="${{-hl}}" y="${{-hw}}" width="${{2 * hl}}" height="${{2 * hw}}" rx="3" fill="${{C.ivory}}" fill-opacity="0.95" stroke="${{C.trail}}" stroke-width="2"/><path d="M ${{hl - 8}} -6 L ${{hl - 1}} 0 L ${{hl - 8}} 6" fill="none" stroke="${{C.ground}}" stroke-width="2.5"/></g>`);
add('</g>');
// right panel
const X = 1140;
let cov = 0; for (const [ct, v] of D.coverage) if (ct <= t) cov = v;
const el_t = Math.max(0, t - D.t0);
const mm = String(Math.floor(el_t / 60)).padStart(2, '0'), ss = String(Math.floor(el_t % 60)).padStart(2, '0');
add(`<text x="${{X}}" y="92" class="sans" font-size="16" fill="${{C.teal}}" letter-spacing="0.25em">${{D.mission.toUpperCase().replace('_', ' ')}} · SEED ${{D.seed}}</text>`);
add(`<text x="${{X}}" y="150" class="sans" font-size="40" font-weight="600" fill="#ffffff">Cover 70% of an 8 m disc,</text>`);
add(`<text x="${{X}}" y="200" class="sans" font-size="40" font-weight="600" fill="#ffffff">then return home.</text>`);
const tile = (y, label, value, unit, note) => {{
  add(`<text x="${{X}}" y="${{y}}" class="sans" font-size="13" fill="${{C.muted}}" letter-spacing="0.18em">${{label}}</text>`);
  add(`<text x="${{X}}" y="${{y + 62}}" class="mono" font-size="56" fill="${{C.ivory}}">${{value}}<tspan font-size="24" fill="${{C.muted}}"> ${{unit}}</tspan></text>`);
  if (note) add(`<text x="${{X}}" y="${{y + 96}}" class="sans" font-size="15" fill="${{C.muted}}">${{note}}</text>`);
}};
tile(300, 'SIM TIME', `${{mm}}:${{ss}}`, '', '');
tile(430, 'COVERAGE', (100 * cov).toFixed(0), '%', 'gate 70% · counted when the rover drives through a cell');
// progress bar to the gate
add(`<rect x="${{X}}" y="548" width="640" height="6" rx="3" fill="#ffffff1a"/>`);
add(`<rect x="${{X}}" y="548" width="${{Math.min(1, cov) * 640}}" height="6" rx="3" fill="${{C.gold}}"/>`);
add(`<line x1="${{X + 0.7 * 640}}" y1="538" x2="${{X + 0.7 * 640}}" y2="564" stroke="${{C.ivory}}" stroke-width="2"/>`);
tile(620, 'GOALS SENT', String(D.sent.filter(s => s <= t).length), '', 'chosen by the mission manager, none by hand');
const done = t >= D.t_end - 0.5;
if (done) {{
  add(`<text x="${{X}}" y="830" class="sans" font-size="13" fill="${{C.teal}}" letter-spacing="0.18em">GATE PASSED</text>`);
  add(`<text x="${{X}}" y="866" class="mono" font-size="18" fill="${{C.body}}">ground-truth coverage ${{D.final.coverage.toFixed(2)}} · home ${{D.final.home.toFixed(2)}} m · ${{D.final.contacts}} rock contacts</text>`);
}}
// legend
const L = [[C.trail, 'SLAM path'], [C.plan, 'Goals'], [C.rock, 'Rocks (ground truth)'], ['#2ab289', 'Visited cells']];
L.forEach(([c, label], i) => {{
  const lx = X + (i % 2) * 320, ly = 940 + Math.floor(i / 2) * 32;
  add(`<rect x="${{lx}}" y="${{ly - 12}}" width="14" height="14" rx="3" fill="${{c}}" fill-opacity="0.7"/>`);
  add(`<text x="${{lx + 24}}" y="${{ly}}" class="sans" font-size="15" fill="${{C.muted}}">${{label}}</text>`);
}});
add(`<text x="${{X}}" y="1040" class="sans" font-size="11" fill="${{C.muted}}" letter-spacing="0.18em">REPLAY OF GATE RUN LOG · ${{Math.round(D.speed)}}× SIM TIME · OMNILRS LUNAR YARD</text>`);
document.getElementById('s').innerHTML = el.join('');
</script>
"""


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("run", type=Path)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--seconds", type=float, default=20.0, help="video length")
    ap.add_argument("--hold", type=float, default=3.0, help="seconds held on the final frame")
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--jobs", type=int, default=6)
    args = ap.parse_args()
    data = build(args.run)
    n = int(args.seconds * args.fps)
    data["speed"] = (data["t_end"] - data["t0"]) / args.seconds
    args.out.mkdir(parents=True, exist_ok=True)
    page = args.out / "replay.html"
    colours = {k: T[k] for k in ("ground", "hairline", "cyan", "rock", "trail", "plan", "ivory", "teal", "muted",
                                 "body", "gold")}
    page.write_text(PAGE.format(fonts=FONTS.replace("&amp;", "&"), ground=T["ground"], W=W, H=H,
                                data=json.dumps(data), colours=json.dumps(colours), map=json.dumps(MAP)))
    frames = args.out / "frames"
    shutil.rmtree(frames, ignore_errors=True)
    frames.mkdir()

    def shoot(i):
        t = data["t0"] + (data["t_end"] - data["t0"]) * min(1.0, i / (n - 1))
        out = frames / f"f{i:05d}.png"
        subprocess.run(["google-chrome", "--headless=new", "--disable-gpu", "--hide-scrollbars",
                        "--force-device-scale-factor=1", "--virtual-time-budget=3000",
                        f"--window-size={W},{H + 200}", f"--screenshot={out}",
                        f"file://{page.resolve()}#t={t:.3f}"], check=True, capture_output=True)
        return out
    with ThreadPoolExecutor(args.jobs) as pool:
        list(pool.map(shoot, range(n)))
    mp4 = args.out / "replay.mp4"
    hold = int(args.hold * args.fps)
    vf = f"crop={W}:{H}:0:0,tpad=stop_mode=clone:stop={hold}"
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(args.fps), "-i", str(frames / "f%05d.png"),
                    "-vf", vf, "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", "-movflags", "+faststart",
                    str(mp4)], check=True)
    gif = args.out / "replay.gif"
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", str(mp4), "-vf",
                    "fps=12,scale=960:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=96[p];[b][p]paletteuse=dither=bayer",
                    str(gif)], check=True)
    shutil.rmtree(frames)
    print(mp4, gif, f"speed {data['speed']:.0f}x", sep="\n")


if __name__ == "__main__":
    main()
