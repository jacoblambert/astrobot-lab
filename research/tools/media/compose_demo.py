#!/usr/bin/env python3
"""Compose the demo videos from a capture (demo_recorder.py), a chase render (render_chase.py) and a
bird's-eye render (render_bev.py) made with the same --start/--speed:

  hero.mp4         chase view, camera and estimated-traversability map picture-in-picture, goal counter
  loop_camera.mp4  loop_chase.mp4  loop_map.mp4   short 16:9 loops of one leg, for slides

Everything shown is the robot's own estimate (no ground truth). Text overlays are rendered by
headless Chrome so the brand fonts load.

  compose_demo.py --capture runs/media/raw/demo42b --chase runs/media/chase42b --bev runs/media/bev42b \
      --start <t0> --out runs/media/demo42b
"""
import argparse
import bisect
import json
import math
import re
import subprocess
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

HERE = Path(__file__).resolve().parent
W, H, FPS = 1920, 1080, 30
CAM_BOX = (1328, 32, 560, 315)   # x, y, w, h
MAP_BOX = (1328, 363, 560, 560)
MAP_CROP = (420, 0, 1500, 1080)  # bird's-eye frame, square around the rover
WORLD_INSET = (1260, 32, 620, 349)  # --world: the rover's own map, top right

OVERLAY = """<!doctype html><meta charset="utf-8">
<link rel="stylesheet" href="https://fonts.googleapis.com/css2?family=Inter:wght@500;600&family=JetBrains+Mono:wght@500&display=swap">
<style>html,body{{margin:0;background:transparent;width:1920px;height:1080px;overflow:hidden}}
.tag{{position:absolute;font:500 18px 'JetBrains Mono',monospace;letter-spacing:.16em;color:#dce7f3;
background:rgba(11,17,25,.85);border:1px solid #243349;border-radius:4px;padding:5px 10px}}
.lower{{position:absolute;left:40px;top:922px;display:flex;flex-direction:column;gap:6px;
background:rgba(5,10,18,.82);border:1px solid #243349;border-radius:10px;padding:14px 20px 16px}}
.goal{{font:600 40px Inter,sans-serif;color:#fff}}
.meta{{font:500 19px 'JetBrains Mono',monospace;letter-spacing:.12em;color:#c3cfdd}}
.frame{{position:absolute;border:1px solid #3cceec59;border-radius:12px}}
</style>
<div class="frame" style="left:{cx}px;top:{cy}px;width:{cw}px;height:{ch}px"></div>
<div class="frame" style="left:{mx}px;top:{my}px;width:{mw}px;height:{mh}px"></div>
<div class="tag" style="left:{tcx}px;top:{tcy}px">CAMERA</div>
<div class="tag" style="left:{tmx}px;top:{tmy}px">EST. TRAVERSABILITY + PLAN</div>
<div class="tag" style="left:48px;top:40px">LIDAR + SLAM MAP</div>
<div class="lower"><div class="goal">{goal}</div><div class="meta">{meta}</div></div>
"""
# --world: the simulator world view is the main picture, the rover's own LiDAR + SLAM map is the one inset
WORLD_OVERLAY = """<!doctype html><meta charset="utf-8">
<link rel="stylesheet" href="https://fonts.googleapis.com/css2?family=Inter:wght@500;600&family=JetBrains+Mono:wght@500&display=swap">
<style>html,body{{margin:0;background:transparent;width:1920px;height:1080px;overflow:hidden}}
.tag{{position:absolute;font:500 16px 'JetBrains Mono',monospace;letter-spacing:.14em;color:#dce7f3;
background:rgba(11,17,25,.82);border:1px solid #243349;border-radius:4px;padding:4px 9px}}
.lower{{position:absolute;left:40px;top:988px;background:rgba(5,10,18,.72);border:1px solid #243349;border-radius:8px;
padding:8px 16px 9px}}
.goal{{font:600 28px Inter,sans-serif;color:#fff}}
.frame{{position:absolute;border:1px solid #3cceec59;border-radius:12px}}
</style>
<div class="frame" style="left:{ix}px;top:{iy}px;width:{iw}px;height:{ih}px"></div>
<div class="tag" style="left:{tix}px;top:{tiy}px">ROVER'S OWN MAP · LIDAR + SLAM</div>
<div class="tag" style="left:40px;top:32px">SIMULATOR VIEW</div>
<div class="lower"><div class="goal">{goal}</div></div>
"""
# --swap window: the rover's own map is the main picture, the simulator view the inset
SWAP_OVERLAY = """<!doctype html><meta charset="utf-8">
<link rel="stylesheet" href="https://fonts.googleapis.com/css2?family=Inter:wght@500;600&family=JetBrains+Mono:wght@500&display=swap">
<style>html,body{{margin:0;background:transparent;width:1920px;height:1080px;overflow:hidden}}
.tag{{position:absolute;font:500 16px 'JetBrains Mono',monospace;letter-spacing:.14em;color:#dce7f3;
background:rgba(11,17,25,.82);border:1px solid #243349;border-radius:4px;padding:4px 9px}}
.key{{position:absolute;left:40px;top:72px;display:flex;gap:18px;font:500 14px 'JetBrains Mono',monospace;
letter-spacing:.12em;color:#c3cfdd;background:rgba(11,17,25,.72);border:1px solid #243349;border-radius:4px;padding:5px 10px}}
.key i{{display:inline-block;width:10px;height:10px;border-radius:5px;margin-right:7px;vertical-align:-1px}}
.lower{{position:absolute;left:40px;top:988px;background:rgba(5,10,18,.72);border:1px solid #243349;border-radius:8px;
padding:8px 16px 9px}}
.goal{{font:600 28px Inter,sans-serif;color:#fff}}
.frame{{position:absolute;border:1px solid #3cceec59;border-radius:12px}}
</style>
<div class="frame" style="left:{ix}px;top:{iy}px;width:{iw}px;height:{ih}px"></div>
<div class="tag" style="left:{tix}px;top:{tiy}px">SIMULATOR VIEW</div>
<div class="tag" style="left:40px;top:32px">ROVER'S OWN MAP · LIDAR + SLAM</div>
<div class="key"><span><i style="background:#80ece2"></i>GROUND</span><span><i style="background:#ff468c"></i>OBSTACLE</span>
<span><i style="background:#e879f9"></i>PLAN</span><span><i style="background:#5eead4"></i>PATH DRIVEN</span></div>
<div class="lower"><div class="goal">{goal}</div></div>
"""
# --compact: one small label, no second line (speed and context go on the slide)
COMPACT = """<style>.lower{{left:40px;top:988px;padding:8px 16px 9px;border-radius:8px;gap:0;
background:rgba(5,10,18,.72)}} .goal{{font:600 28px Inter,sans-serif}} .meta{{display:none}}</style>"""


def goal_events(capture):
    """Goal attempts from the mission events. A goal the planner rejected (goal_failed) is cut from
    the video together with the wait until the operator placed the next one; returns the sent and
    reached times of the goals that were reached, the cut windows and the SLAM track."""
    ev = [json.loads(ln) for ln in (capture / "events.jsonl").read_text().splitlines() if ln.strip()]
    marks = [(e["t"], e["event"]) for e in ev if e["kind"] == "event"
             and e["event"] in ("goal_sent", "goal_succeeded", "goal_failed", "goal_aborted", "goal_timeout")]
    sent, done, cuts, failed, cur = [], [], [], [], None
    for t, name in marks:
        if name == "goal_sent":
            if cuts and cuts[-1][1] is None:
                cuts[-1][1] = t - 1.0
            cur = t
        elif name == "goal_succeeded" and cur is not None:
            sent.append(cur)
            done.append(t)
            cur = None
        elif cur is not None:
            cuts.append([cur - 0.5, None])
            failed.append(t)
            cur = None
    cuts = [(a, b if b is not None else 1e9) for a, b in cuts]
    track = np.array([(e["t"], e["x"], e["y"]) for e in ev if e["kind"] == "gt"])  # distance only
    goals = [(e["t"], e["x"], e["y"]) for e in ev if e["kind"] == "goal"]
    return sent, done, cuts, track, failed, goals


def nearest_before(times, files, t):
    i = bisect.bisect_right(times, t) - 1
    return files[max(i, 0)]


def rounded(img, r=12):
    m = Image.new("L", img.size, 0)
    ImageDraw.Draw(m).rounded_rectangle((0, 0, img.size[0] - 1, img.size[1] - 1), r, fill=255)
    out = Image.new("RGBA", img.size)
    out.paste(img, (0, 0), m)
    return out


def overlay_png(work, key, goal, meta, compact=False, world=False, swap=False):
    out = work / f"overlay_{key}.png"
    if out.exists():
        return Image.open(out).convert("RGBA")
    page = work / f"overlay_{key}.html"
    if world:
        ix, iy, iw, ih = WORLD_INSET
        page.write_text((SWAP_OVERLAY if swap else WORLD_OVERLAY).format(ix=ix - 1, iy=iy - 1, iw=iw, ih=ih, tix=ix + 12, tiy=iy + 12, goal=goal))
    else:
        _overlay_page(page, goal, meta, compact)
    return _shoot(page, out)


def _overlay_page(page, goal, meta, compact):
    cx, cy, cw, ch = CAM_BOX
    mx, my, mw, mh = MAP_BOX
    page.write_text(OVERLAY.format(cx=cx - 1, cy=cy - 1, cw=cw, ch=ch, mx=mx - 1, my=my - 1, mw=mw, mh=mh,
                                   tcx=cx + 14, tcy=cy + 14, tmx=mx + 14, tmy=my + 14, goal=goal, meta=meta)
                    + (COMPACT.format() if compact else ""))


def _shoot(page, out):
    subprocess.run(["google-chrome", "--headless=new", "--disable-gpu", "--hide-scrollbars",
                    "--force-device-scale-factor=1", "--default-background-color=00000000",
                    "--virtual-time-budget=4000", f"--window-size={W},{H + 200}", f"--screenshot={out}",
                    f"file://{page.resolve()}"], check=True, capture_output=True)
    im = Image.open(out).convert("RGBA").crop((0, 0, W, H))
    im.save(out)
    return im


def encode(frames_dir, mp4, crf=18):
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(FPS), "-i", str(frames_dir / "f%05d.jpg"),
                    "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", str(crf), "-movflags", "+faststart", str(mp4)],
                   check=True)


def world_main(args, sent, done, track, out):
    """--world: the rendered simulator view (render_world.py: beacons, trail) as the main picture, the rover's own
    LiDAR + SLAM map (render_chase.py, same --start/--speed) as the inset, one compact goal label."""
    idx = [json.loads(ln) for ln in (args.world / "index.jsonl").read_text().splitlines() if ln.strip()]
    wt, wn = [r["t"] for r in idx], [r["n"] for r in idx]
    chase = sorted((args.chase / "frames").glob("f*.png"))
    end = args.end if args.end is not None else done[-1] + 2.0
    n_goals = len(sent)
    work = out / "work"
    frames = work / args.name
    frames.mkdir(parents=True, exist_ok=True)
    keep = (track[:, 0] >= sent[0]) & (track[:, 0] <= done[-1])
    dist = float(np.sum(np.hypot(np.diff(track[keep, 1]), np.diff(track[keep, 2]))))
    print(f"world view: {len(idx)} frames, distance first goal to last arrival {dist:.1f} m")
    ix, iy, iw, ih = WORLD_INSET
    swap = tuple(float(v) for v in args.swap.split(",")) if args.swap else None
    k = 0
    while True:
        t = args.start + k * args.speed / FPS
        if t > end:
            break
        g, reached = bisect.bisect_right(sent, t), bisect.bisect_right(done, t)
        label = ("Ready" if g == 0 else f"All {n_goals} goals reached" if reached >= n_goals
                 else f"Goal {g} of {n_goals}")
        i = min(max(bisect.bisect_left(wt, t), 0), len(wt) - 1)
        if i > 0 and abs(wt[i - 1] - t) < abs(wt[i] - t):
            i -= 1
        world = Image.open(args.world / f"{wn[i]:06d}.jpg").convert("RGB").resize((W, H), Image.LANCZOS)
        rover = Image.open(chase[min(k, len(chase) - 1)]).convert("RGB")
        # swap weight: 0 = simulator view main, 1 = rover map main; linear crossfade of `fade` sim seconds
        a = 0.0
        if swap:
            fade = 0.5 * args.speed  # 0.5 s of video
            a = float(np.clip(min(t - swap[0], swap[1] - t) / fade + 0.5, 0.0, 1.0))
        out_rgb = None
        for wgt, main, inset in ((1 - a, world, rover), (a, rover, world)):
            if wgt <= 0:
                continue
            fr = main.copy()
            ins = inset.resize((iw, ih), Image.LANCZOS)
            fr.paste(rounded(ins), (ix, iy), rounded(ins))
            out_rgb = fr if out_rgb is None else Image.blend(out_rgb, fr, wgt)
        sw = a > 0.5  # labels switch at the middle of the crossfade
        ov = overlay_png(work, f"w_{g}_{reached}" + ("_s" if sw else ""), label, "", world=True, swap=sw)
        out_rgb = Image.alpha_composite(out_rgb.convert("RGBA"), ov).convert("RGB")
        out_rgb.save(frames / f"f{k:05d}.jpg", quality=92)
        k += 1
    last = Image.open(frames / f"f{k - 1:05d}.jpg")
    for _ in range(int(args.hold * FPS)):
        last.save(frames / f"f{k:05d}.jpg", quality=92)
        k += 1
    encode(frames, out / f"{args.name}.mp4", crf=21)
    print(out / f"{args.name}.mp4", f"{k / FPS:.1f} s")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--capture", type=Path, required=True)
    ap.add_argument("--chase", type=Path, required=True)
    ap.add_argument("--bev", type=Path, default=None)
    ap.add_argument("--world", type=Path, default=None, help="render_world.py output: main picture (headless captures)")
    ap.add_argument("--swap", default=None, help="--world: sim-time window a,b with the rover's map as main picture")
    ap.add_argument("--end", type=float, default=None, help="--world: last sim time (default: last goal + 2 s)")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--speed", type=float, default=8.0, help="must match the chase render")
    ap.add_argument("--start", type=float, default=99.0, help="must match the chase render")
    ap.add_argument("--loop", default="233.3,268", help="sim-time window for the slide loops")
    ap.add_argument("--keep-failed", action="store_true",
                    help="do not cut a rejected goal: show it as blocked, then the re-placed goal, in real order")
    ap.add_argument("--compact", action="store_true", help="one small goal label, no speed line")
    ap.add_argument("--hero-only", action="store_true", help="skip the slide loops")
    ap.add_argument("--hold", type=float, default=0.0, help="seconds to hold the last frame")
    ap.add_argument("--name", default="hero", help="output name for the hero video")
    args = ap.parse_args()
    out = args.out
    work = out / "work"
    hero_dir = work / args.name
    hero_dir.mkdir(parents=True, exist_ok=True)
    for d in ("hero", "loop_camera", "loop_chase", "loop_map"):
        (work / d).mkdir(parents=True, exist_ok=True)
    sent, done, cuts, slam, failed, goals = goal_events(args.capture)
    if args.world:
        return world_main(args, sent, done, slam, out)
    if args.keep_failed:
        cuts = []
    print("reached", len(done), "cuts", cuts)
    dist = 0.0
    if done:  # distance shown in the video: first goal to last arrival minus the cut windows (simulator track)
        keep = (slam[:, 0] >= sent[0]) & (slam[:, 0] <= done[-1])
        for a, b in cuts:
            keep &= ~((slam[:, 0] >= a) & (slam[:, 0] <= b))
        idx = np.flatnonzero(keep)
        for run in np.split(idx, np.flatnonzero(np.diff(idx) > 1) + 1):
            seg = slam[run]
            dist += float(np.sum(np.hypot(np.diff(seg[:, 1]), np.diff(seg[:, 2]))))
    print(f"distance shown {dist:.1f} m")
    cams = sorted((int(p.stem) * 1e-9, p) for p in (args.capture / "camera").glob("*.jpg"))
    cam_t, cam_f = [c[0] for c in cams], [c[1] for c in cams]
    chase = sorted((args.chase / "frames").glob("f*.png"))
    lo, hi = (float(v) for v in args.loop.split(","))
    n_goals = len(sent)
    k_loop = {"loop_camera": 0, "loop_chase": 0, "loop_map": 0}
    kh = 0
    for k, cf in enumerate(chase):
        t = args.start + k * args.speed / FPS
        if any(a <= t <= b for a, b in cuts):
            continue
        g = bisect.bisect_right(sent, t)  # goals sent so far
        reached = bisect.bisect_right(done, t)
        if g == 0:
            label, meta = "Ready", f"{args.speed:.0f}× SIM TIME"
        elif reached >= n_goals:
            label, meta = f"All {n_goals} goals reached", f"{args.speed:.0f}× SIM TIME · {dist:.0f} M THROUGH ROCKS"
        else:
            label, meta = f"Goal {g} of {n_goals}", f"{args.speed:.0f}× SIM TIME · THE OPERATOR ONLY PLACES GOALS"
        tag = "n"
        if args.keep_failed:  # a rejected goal: blocked until the operator re-places it, then the same goal number
            for tf in failed:
                nxt = [gs for gs in sent if gs > tf]
                if not nxt:
                    continue
                gi = bisect.bisect_right(done, tf) + 1  # goals reached before the failure, plus this one
                if tf <= t < nxt[0]:
                    label, tag = f"Goal {gi} blocked", "b"
                elif nxt[0] <= t and reached < gi:
                    old = [gg for gg in goals if gg[0] <= tf][-1]
                    new = [gg for gg in goals if gg[0] <= nxt[0] + 0.1][-1]
                    label, tag = f"Goal {gi} of {n_goals} · moved {math.hypot(new[1] - old[1], new[2] - old[2]):.0f} m", "m"
                elif t < tf and reached == gi - 1:
                    label, tag = f"Goal {gi} of {n_goals}", "a"
        for a, b in cuts:  # say so for 3 s of video after a cut
            if b < 1e8 and 0 <= t - b <= 3 * args.speed:
                label, meta, tag = f"Goal {g} of {n_goals}, re-placed", (
                    f"PLANNER REJECTED THE FIRST SPOT · {b - a:.0f} SIM-S CUT"), "c"
        ov = overlay_png(work, f"{'c7' if args.compact else 'v5'}_{g}_{reached}_{tag}", label, meta, args.compact)
        frame = Image.open(cf).convert("RGB")
        cam = Image.open(nearest_before(cam_t, cam_f, t)).convert("RGB")
        bev = Image.open(args.bev / "frames" / cf.name).convert("RGB")
        cx, cy, cw, ch = CAM_BOX
        frame.paste(rounded(cam.resize((cw, ch), Image.LANCZOS)), (cx, cy), rounded(cam.resize((cw, ch))))
        mx, my, mw, mh = MAP_BOX
        mp = bev.crop(MAP_CROP).resize((mw, mh), Image.LANCZOS)
        frame.paste(rounded(mp), (mx, my), rounded(mp))
        frame = Image.alpha_composite(frame.convert("RGBA"), ov).convert("RGB")
        frame.save(hero_dir / f"f{kh:05d}.jpg", quality=92)
        kh += 1
        if not args.hero_only and lo <= t <= hi:  # slide loops: 1280x720, 16:9
            i = k_loop["loop_camera"]
            cam.resize((1280, 720), Image.LANCZOS).save(work / "loop_camera" / f"f{i:05d}.jpg", quality=90)
            Image.open(cf).convert("RGB").resize((1280, 720), Image.LANCZOS).save(
                work / "loop_chase" / f"f{i:05d}.jpg", quality=90)
            bev.resize((1280, 720), Image.LANCZOS).save(work / "loop_map" / f"f{i:05d}.jpg", quality=90)
            for key in k_loop:
                k_loop[key] += 1
    if args.hold > 0:  # hold the last frame
        last = Image.open(hero_dir / f"f{kh - 1:05d}.jpg")
        for _ in range(int(args.hold * FPS)):
            last.save(hero_dir / f"f{kh:05d}.jpg", quality=92)
            kh += 1
    encode(hero_dir, out / f"{args.name}.mp4", crf=21)
    if args.hero_only:
        return
    for key in k_loop:
        encode(work / key, out / f"{key}.mp4", crf=22)
    # stills for posters
    for name in ("hero", "loop_camera", "loop_chase", "loop_map"):
        files = sorted((work / name).glob("*.jpg"))
        Image.open(files[len(files) // 2]).save(out / f"{name}_still.jpg", quality=92)
    print(*sorted(p.name for p in out.glob("*.mp4")))


if __name__ == "__main__":
    main()
