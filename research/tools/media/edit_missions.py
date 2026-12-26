#!/usr/bin/env python3
"""Edit a mission clip from one capture_demo.sh run (launch video, never gate evidence).

All views come from the same run and are placed on one sim-time axis:
  isaac    the Isaac Sim GUI viewport (x11grab, wall clock; sync.jsonl maps wall time to sim time)
  console  Ops console screenshots (wall ms in the file name), cropped to the map and status panels
  camera   the rover's front camera (demo_recorder.py, sim ns in the file name)
  chase    render_chase.py frames of the rover's own SLAM map (rendered with --start/--speed)
  card     a full-frame text card (title or measured result)
Text is rendered by headless Chrome so the brand fonts load. Every shot is labelled with its view
and carries the sim clock; SPEED_BADGE=1 adds a per-shot speed badge (the EDL records every speed).

  edit_missions.py plan.json out.mp4      (plan: see the V6 production notes)
"""
import bisect
import hashlib
import html
import json
import subprocess
import os
import sys
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

W, H, FPS = 1920, 1080, 30
UI = float(os.environ.get('UI_SCALE', '1'))   # overlay scale; 1.5 for the half-width slide cut
CACHE = Path('/tmp/claude-1000/edit_missions_text')
FONTS = ('<link rel="stylesheet" href="https://fonts.googleapis.com/css2?family=Inter:wght@400;500;600'
         '&family=Space+Grotesk:wght@600&family=JetBrains+Mono:wght@500&display=swap">')
CSS = """html,body{margin:0;width:1920px;height:1080px;overflow:hidden;background:transparent}
.tag{position:absolute;left:40px;top:36px;font:500 30px 'JetBrains Mono',monospace;letter-spacing:.12em;color:#e6edf5;
 background:rgba(9,13,20,.82);border:1px solid #2b3a4f;border-radius:6px;padding:8px 14px}
.speed{position:absolute;right:40px;top:36px;font:500 30px 'JetBrains Mono',monospace;letter-spacing:.1em;color:#e6edf5;
 background:rgba(9,13,20,.82);border:1px solid #2b3a4f;border-radius:6px;padding:8px 14px}
.low{position:absolute;left:40px;bottom:40px;max-width:1440px;background:rgba(9,13,20,.86);border:1px solid #2b3a4f;
 border-radius:8px;padding:10px 16px 12px}
.l1{font:600 38px 'Space Grotesk',Inter,sans-serif;color:#fff;letter-spacing:-.01em;white-space:nowrap}
.l2{font:500 26px Inter,sans-serif;color:#cfd8e3;margin-top:4px;line-height:1.3}
.mono{font-family:'JetBrains Mono',monospace;font-size:24px;color:#9fe8d3}
.card{position:absolute;inset:0;background:#0d0f17;display:flex;flex-direction:column;justify-content:center;padding:0 160px}
.k{font:500 26px 'JetBrains Mono',monospace;color:#3cceec;letter-spacing:.12em}
.t{font:600 68px 'Space Grotesk',Inter,sans-serif;color:#fff;letter-spacing:-.02em;margin-top:18px;white-space:nowrap}
.s{font:400 30px Inter,sans-serif;color:#d4d4d8;margin-top:22px;line-height:1.35}
.m{display:flex;gap:80px;margin-top:56px}
.mv{font:500 64px 'JetBrains Mono',monospace;color:#fff}
.mk{font:400 26px Inter,sans-serif;color:#a1a1aa;margin-top:6px}
.f{font:400 28px Inter,sans-serif;color:#a1a1aa;margin-top:56px;line-height:1.45}
""" + (f""".tag,.speed,.low{{zoom:{UI}}} .low{{max-width:{1300 / UI:.0f}px}}
.k{{font-size:{26 * UI:.0f}px}} .s{{font-size:{30 * UI:.0f}px}} .mk{{font-size:{26 * UI:.0f}px}} .f{{font-size:{24 * UI:.0f}px}}
.card .mono{{font-size:{24 * UI:.0f}px; white-space:nowrap}}
""" if UI != 1 else "")


def text_png(body):
    CACHE.mkdir(parents=True, exist_ok=True)
    doc = f'<!doctype html><meta charset="utf-8">{FONTS}<style>{CSS}</style>{body}'
    key = hashlib.sha1(doc.encode()).hexdigest()[:16]
    png = CACHE / f'{key}.png'
    if not png.exists():
        src = CACHE / f'{key}.html'
        src.write_text(doc)
        subprocess.run(['google-chrome', '--headless=new', '--disable-gpu', '--hide-scrollbars', '--virtual-time-budget=4000',
                        '--default-background-color=00000000', '--window-size=1920,1080', f'--user-data-dir={CACHE}/chrome',
                        f'--screenshot={png}', f'file://{src}'], capture_output=True, timeout=120)
    return Image.open(png).convert('RGBA')


def esc(s):
    return html.escape(s, quote=False)


class Run:
    def __init__(self, media, chase=None, chase_start=0.0, chase_speed=8.0, isaac_crop=None, console_crop=None, console_masks=None,
                 worlds=None):
        self.media = Path(media)
        # headless captures: world views rendered by render_world.py, frames indexed by sim time (index.jsonl)
        self.worlds = {}
        for name, d in (worlds or {}).items():
            idx = [json.loads(l) for l in (Path(d) / 'index.jsonl').read_text().splitlines() if l.strip()]
            self.worlds[name] = (Path(d), [r['t'] for r in idx], [r['n'] for r in idx])
        sync = [json.loads(line) for line in (self.media / 'sync.jsonl').read_text().splitlines() if line.strip()]
        self.sync_state = [r['s'].get('state', '') for r in sync if r['s'].get('simTime') is not None]
        sync = [(r['wall'], r['s']['simTime']) for r in sync if r['s'].get('simTime') is not None]
        self.sync_sim = np.array([s for _, s in sync])
        self.sync_wall = np.array([w for w, _ in sync])
        self.console = sorted((int(p.stem), p) for p in (self.media / 'console').glob('*.jpg'))
        self.console_t = [w for w, _ in self.console]
        self.cam = sorted((int(p.stem), p) for p in (self.media / 'recorder/camera').glob('*.jpg'))
        self.cam_t = [t for t, _ in self.cam]
        if (self.media / 'isaac.mkv').exists():   # GUI captures (x11grab) only
            self.isaac_wall0 = (self.media / 'isaac_geometry.txt').stat().st_mtime + float(
                (self.media / 'isaac_offset.txt').read_text()) if (self.media / 'isaac_offset.txt').exists() else \
                (self.media / 'isaac_geometry.txt').stat().st_mtime
            self.cap = cv2.VideoCapture(str(self.media / 'isaac.mkv'))
            self.isaac_fps = self.cap.get(cv2.CAP_PROP_FPS) or 10.0
        self.cap_idx, self.cap_frame = -1, None
        self.chase, self.chase_start, self.chase_speed = (Path(chase) if chase else None), chase_start, chase_speed
        self.isaac_crop = isaac_crop          # x, y, w, h in the window capture
        self.console_crop = console_crop or (274, 112, 1636, 920)   # map + side panels, below the header
        self.console_masks = console_masks or []   # x, y, w, h in screenshot pixels: hide known display bugs (documented)

    def wall(self, t):
        return float(np.interp(t, self.sync_sim, self.sync_wall))

    def isaac(self, t):
        idx = int(round((self.wall(t) - self.isaac_wall0) * self.isaac_fps))
        if idx < self.cap_idx or idx > self.cap_idx + 200:
            self.cap.set(cv2.CAP_PROP_POS_FRAMES, max(idx, 0))
            self.cap_idx = max(idx, 0) - 1
        while self.cap_idx < idx:
            ok, fr = self.cap.read()
            if not ok:
                break
            self.cap_idx += 1
            self.cap_frame = fr
        fr = cv2.cvtColor(self.cap_frame, cv2.COLOR_BGR2RGB)
        im = Image.fromarray(fr)
        if self.isaac_crop:
            x, y, w, h = self.isaac_crop
            im = im.crop((x, y, x + w, y + h))
        return im.resize((W, H), Image.LANCZOS)

    def world(self, name, t):
        d, ts, ns = self.worlds[name]
        i = min(max(bisect.bisect_left(ts, t), 0), len(ts) - 1)
        if i > 0 and abs(ts[i - 1] - t) < abs(ts[i] - t):
            i -= 1
        return Image.open(d / f'{ns[i]:06d}.jpg').convert('RGB').resize((W, H), Image.LANCZOS)

    def console_map(self, t):
        return self.console_img(t, crop=(290, 236, 820, 461))

    def console_img(self, t, crop=None):
        ms = self.wall(t) * 1000.0
        i = min(max(bisect.bisect_left(self.console_t, ms), 0), len(self.console) - 1)
        if i > 0 and abs(self.console_t[i - 1] - ms) < abs(self.console_t[i] - ms):
            i -= 1
        im = Image.open(self.console[i][1]).convert('RGB')
        for mx, my, mw, mh in self.console_masks:
            bg = im.getpixel((mx - 3, my + mh // 2))
            im.paste(bg, (mx, my, mx + mw, my + mh))
        x, y, w, h = crop or self.console_crop
        return im.crop((x, y, x + w, y + h)).resize((W, H), Image.LANCZOS)

    def camera(self, t):
        ns = t * 1e9
        i = min(max(bisect.bisect_left(self.cam_t, ns), 0), len(self.cam) - 1)
        im = Image.open(self.cam[i][1]).convert('RGB')
        # presentation-only display adjustment (labelled on screen): the simulated camera is dark
        arr = np.asarray(im).astype(np.float32)
        arr = np.clip((arr - 4.0) * 1.35, 0, 255).astype(np.uint8)
        im = Image.fromarray(arr)
        iw, ih = im.size
        th = int(iw * 9 / 16)
        if th < ih:
            im = im.crop((0, (ih - th) // 2, iw, (ih - th) // 2 + th))
        return im.resize((W, H), Image.LANCZOS)

    def chase_img(self, t):
        k = int(round((t - self.chase_start) * FPS / self.chase_speed))
        f = self.chase / 'frames' / f'f{k:05d}.png'
        if not f.exists():
            fs = sorted((self.chase / 'frames').glob('f*.png'))
            f = fs[min(max(k, 0), len(fs) - 1)]
        return Image.open(f).convert('RGB').resize((W, H), Image.LANCZOS)


MONO = '/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf'
INSET = (1260, int(36 * UI), 620, 349)   # x, y, w, h (top right; the sim clock sits bottom right)
SPEED_BADGE = os.environ.get('SPEED_BADGE', '0') == '1'   # per-shot speed badge (off: speeds go in the slide notes)


def clock(im, t, bottom=False):
    """Sim clock (mm:ss since the simulation started), bottom right; a little higher on console shots."""
    d = ImageDraw.Draw(im)
    font = ImageFont.truetype(MONO, int(28 * UI))
    m, sec = divmod(int(t), 60)
    txt = f'SIM CLOCK {m:02d}:{sec:02d}'
    w = d.textlength(txt, font=font)
    bh = int(50 * UI)
    x = W - 40 * UI - w - 28 * UI
    y = (H - 104 * UI - bh) if bottom else (H - 40 * UI - bh)
    d.rounded_rectangle((x, y, W - 40 * UI, y + bh), 6, fill=(9, 13, 20), outline=(43, 58, 79))
    d.text((x + 14 * UI, y + 9 * UI), txt, font=font, fill=(159, 232, 211))


def state_at(run, t):
    i = min(max(int(np.searchsorted(run.sync_sim, t)), 0), len(run.sync_state) - 1)
    return run.sync_state[i]


def evidence(run, t, speed, title):
    """Uncut layout: Isaac world view, console and camera at the same sim time, with the sim clock."""
    im = Image.new('RGB', (W, H), (13, 15, 23))
    im.paste(run.isaac(t).resize((1280, 720), Image.LANCZOS), (0, 0))
    if run.wall(t) * 1000.0 > run.console_t[-1] + 5000:   # console recording ended (capture fault): say so, never freeze it
        ImageDraw.Draw(im).text((1310, 160), 'Ops console recording ended here\n(capture fault, not a rover event)',
                                font=ImageFont.truetype(MONO, 22), fill=(160, 170, 182))
    else:
        im.paste(run.console_img(t).resize((640, 360), Image.LANCZOS), (1280, 0))
    im.paste(run.camera(t).resize((640, 360), Image.LANCZOS), (1280, 360))
    d = ImageDraw.Draw(im)
    big, mid, small = ImageFont.truetype(MONO, 64), ImageFont.truetype(MONO, 30), ImageFont.truetype(MONO, 22)
    m, sec = divmod(int(t), 60)
    d.text((48, 760), f'SIM {m:02d}:{sec:02d}', font=big, fill=(255, 255, 255))
    d.text((48, 850), f'{title}', font=mid, fill=(220, 228, 238))
    d.text((48, 900), f'mission state: {state_at(run, t)}   ·   uncut, constant {speed:g}× sim time', font=small, fill=(160, 170, 182))
    d.text((48, 940), 'Left: Isaac Sim world view. Right: Ops console (live), rover camera (brightened, not used to drive).', font=small, fill=(160, 170, 182))
    d.text((48, 975), 'One demonstration run in simulation; position and heading fixes are simulated. Not a release test.', font=small, fill=(160, 170, 182))
    return im


TAGS = {'isaac': 'ISAAC SIM · WORLD VIEW', 'console': 'OPS CONSOLE · LIVE',
        'camera': 'ROVER CAMERA · FOR PEOPLE, NOT USED TO DRIVE · BRIGHTENED', 'chase': "ROVER'S OWN MAP · SLAM, ROCKS, PLAN",
        'consolemap': 'OPS CONSOLE · COST MAP, PLAN, NEXT GOALS',
        'world_follow': 'ISAAC SIM · WORLD VIEW', 'world_overview': 'ISAAC SIM · WORLD VIEW'}


def overlay(shot, speed):
    body = f'<div class="tag">{esc(shot.get("tag", TAGS[shot["view"]]))}</div>'
    if speed and SPEED_BADGE:
        pos = ' style="top:auto;bottom:104px"' if shot['view'] in ('console', 'consolemap') else ''
        body += f'<div class="speed"{pos}>{speed:g}× SIM TIME</div>'
    if shot.get('l1') or shot.get('l2'):
        body += (f'<div class="low">{"<div class=l1>" + esc(shot["l1"]) + "</div>" if shot.get("l1") else ""}'
                 f'{"<div class=l2>" + shot["l2"] + "</div>" if shot.get("l2") else ""}</div>')
    return text_png(body)


def card(shot):
    mets = ''.join(f'<div><div class="mv">{esc(v)}</div><div class="mk">{esc(k)}</div></div>' for v, k in shot.get('metrics', []))
    body = (f'<div class="card"><div class="k">{esc(shot.get("kicker", ""))}</div><div class="t">{esc(shot["title"])}</div>'
            f'{"<div class=s>" + shot["sub"] + "</div>" if shot.get("sub") else ""}'
            f'{"<div class=m>" + mets + "</div>" if mets else ""}'
            f'{"<div class=f>" + shot["foot"] + "</div>" if shot.get("foot") else ""}</div>')
    return text_png(body).convert('RGB')


def main():
    plan = json.loads(Path(sys.argv[1]).read_text())
    out = Path(sys.argv[2])
    run = Run(**plan['run'])
    enc = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{W}x{H}',
                            '-r', str(FPS), '-i', '-', '-c:v', 'libx264', '-preset', 'slow', '-crf', '20', '-pix_fmt', 'yuv420p',
                            '-movflags', '+faststart', str(out)], stdin=subprocess.PIPE)
    edl = []
    prev = None
    for shot in plan['shots']:
        n = int(round(shot['dur'] * FPS))
        fade = int(round(shot.get('fade', 0.4) * FPS))
        if shot['view'] == 'card':
            frames = [card(shot)] * n
            speed, t0, t1 = 0, None, None
        elif shot['view'] == 'evidence':
            t0, t1 = shot['t0'], shot['t1']
            speed = round((t1 - t0) / shot['dur'], 1)
            frames = (evidence(run, t0 + (t1 - t0) * k / max(n - 1, 1), speed, shot.get('title', '')) for k in range(n))
        else:
            t0, t1 = shot['t0'], shot['t1']
            speed = round((t1 - t0) / shot['dur'], 1) if t1 > t0 else 0
            ov = overlay(shot, speed)
            views = {'isaac': run.isaac, 'console': run.console_img, 'consolemap': run.console_map, 'camera': run.camera, 'chase': run.chase_img,
                     **{f'world_{k}': (lambda t, k=k: run.world(k, t)) for k in run.worlds}}
            get = views[shot['view']]
            inset = shot.get('inset')
            if inset:
                x, y, w, h = INSET
                iov = text_png(f'<div style="position:absolute;left:{x}px;top:{y}px;width:{w - 2}px;height:{h - 2}px;'
                               f'border:1px solid #3cceec99;border-radius:6px"></div><div class="tag" style="left:{x + 10}px;top:{y + 10}px;'
                               f'font-size:16px;padding:4px 8px">{esc(TAGS[inset].split(" · ")[0])}</div>')
            frames = []
            for k in range(n):
                t = t0 + (t1 - t0) * k / max(n - 1, 1)
                im = get(t).convert('RGBA')
                if inset:
                    x, y, w, h = INSET
                    im.paste(views[inset](t).resize((w, h), Image.LANCZOS).convert('RGBA'), (x, y))
                    im.alpha_composite(iov)
                im.alpha_composite(ov)
                im = im.convert('RGB')
                if speed:
                    clock(im, t, bottom=shot['view'] in ('console', 'consolemap'))
                frames.append(im)
        edl.append(dict(view=shot['view'], t0=t0, t1=t1, dur=shot['dur'], speed=speed))
        last = None
        for k, im in enumerate(frames):
            last = im
            if prev is not None and k < fade:
                im = Image.blend(prev, im, (k + 1) / (fade + 1))
            enc.stdin.write(im.tobytes())
        prev = last
    enc.stdin.close()
    enc.wait()
    out.with_suffix('.edl.json').write_text(json.dumps(dict(plan=sys.argv[1], shots=edl), indent=1))
    print(out, sum(s['dur'] for s in plan['shots']), 's')


if __name__ == '__main__':
    main()
