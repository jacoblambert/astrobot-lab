"""
Text for the film, rendered by headless Chrome so the brand fonts (Inter, Space Grotesk,
JetBrains Mono) load, cached by content. Static pieces (tags, lower thirds, cards) are full-frame
transparent PNGs; changing numbers (sim clock, speed, counters) come from a glyph atlas of
JetBrains Mono so a frame never waits for Chrome.
"""
import hashlib
import html
import os
import subprocess

import cv2
import numpy as np

W, H = 1920, 1080
CACHE = os.environ.get('FILM_TEXT_CACHE', '/tmp/claude-1000/film_text')
FONTS = ('<link rel="stylesheet" href="https://fonts.googleapis.com/css2?family=Inter:wght@400;500;600'
         '&family=Space+Grotesk:wght@500;600;700&family=JetBrains+Mono:wght@400;500&display=swap">')
CSS = """html,body{margin:0;width:1920px;height:1080px;overflow:hidden;background:transparent}
.tag{position:absolute;left:44px;top:40px;font:500 24px 'JetBrains Mono',monospace;letter-spacing:.16em;color:#e6edf5;
 background:rgba(8,11,17,.72);border:1px solid rgba(120,150,180,.28);border-radius:6px;padding:9px 16px 8px;
 display:flex;align-items:center;gap:14px}
.dot{width:10px;height:10px;border-radius:50%;display:inline-block}
.low{position:absolute;left:44px;bottom:48px;max-width:1300px;background:rgba(8,11,17,.80);
 border:1px solid rgba(120,150,180,.25);border-radius:10px;padding:16px 24px 18px;border-left:4px solid var(--acc,#3cceec)}
.l1{font:600 40px 'Space Grotesk',Inter,sans-serif;color:#fff;letter-spacing:-.01em;white-space:nowrap}
.l2{font:400 26px Inter,sans-serif;color:#c9d3df;margin-top:6px;line-height:1.35}
.legend{position:absolute;right:44px;bottom:48px;background:rgba(8,11,17,.80);border:1px solid rgba(120,150,180,.25);
 border-radius:10px;padding:14px 20px;font:400 22px Inter,sans-serif;color:#d4dbe4;line-height:1.75}
.sw{display:inline-block;width:16px;height:16px;border-radius:4px;margin-right:12px;vertical-align:-2px}
.ring{display:inline-block;width:12px;height:12px;border-radius:50%;margin-right:12px;vertical-align:-1px;border:3px solid}
.card{position:absolute;inset:0;background:radial-gradient(ellipse at 30% 40%,#121a26 0%,#0a0d13 70%);
 display:flex;flex-direction:column;justify-content:center;padding:0 170px}
.k{font:500 26px 'JetBrains Mono',monospace;color:#3cceec;letter-spacing:.16em}
.t{font:600 76px 'Space Grotesk',Inter,sans-serif;color:#fff;letter-spacing:-.02em;margin-top:20px;line-height:1.08}
.s{font:400 32px Inter,sans-serif;color:#c9d0da;margin-top:26px;line-height:1.4;max-width:1450px}
.m{display:flex;gap:84px;margin-top:64px}
.mv{font:500 70px 'JetBrains Mono',monospace;color:#fff;letter-spacing:-.02em}
.mu{font-size:38px;color:#a8b3c2;margin-left:6px}
.mk{font:400 26px Inter,sans-serif;color:#9aa5b4;margin-top:8px}
.f{font:400 24px Inter,sans-serif;color:#7f8a99;margin-top:64px;line-height:1.5}
.title{position:absolute;left:0;right:0;top:0;bottom:0;display:flex;flex-direction:column;justify-content:center;
 align-items:center;text-align:center}
.big{font:700 150px 'Space Grotesk',Inter,sans-serif;color:#fff;letter-spacing:.02em;text-shadow:0 4px 40px rgba(0,0,0,.6)}
.ver{font:500 40px 'JetBrains Mono',monospace;color:#3cceec;letter-spacing:.2em;margin-top:6px;text-shadow:0 2px 20px rgba(0,0,0,.8)}
.sub{font:400 34px Inter,sans-serif;color:#e7ecf2;margin-top:34px;text-shadow:0 2px 18px rgba(0,0,0,.9)}
.atlas{position:absolute;left:0;top:0;font:500 SIZEpx 'JetBrains Mono',monospace;color:#fff;white-space:nowrap}
.atlas span{display:inline-block;width:CELLpx;height:LINEpx;text-align:center;line-height:LINEpx}
"""


def esc(s):
    return html.escape(str(s), quote=False)


def _chrome(doc, size=(W, H)):
    os.makedirs(CACHE, exist_ok=True)
    key = hashlib.sha1((doc + repr(size)).encode()).hexdigest()[:16]
    png = os.path.join(CACHE, f'{key}.png')
    if not os.path.exists(png):
        src = os.path.join(CACHE, f'{key}.html')
        with open(src, 'w') as f:
            f.write(doc)
        subprocess.run(['google-chrome', '--headless=new', '--disable-gpu', '--hide-scrollbars',
                        '--virtual-time-budget=6000', '--default-background-color=00000000',
                        f'--window-size={size[0]},{size[1]}', f'--user-data-dir={CACHE}/chrome',
                        f'--screenshot={png}', f'file://{src}'], capture_output=True, timeout=180)
    img = cv2.imread(png, cv2.IMREAD_UNCHANGED)
    if img is None:
        raise RuntimeError(f'text render failed: {png}')
    if img.ndim == 2:
        img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    if img.shape[2] == 3:  # fully opaque pages come back without alpha
        img = np.dstack([img, np.full(img.shape[:2], 255, np.uint8)])
    return img


def page(body, css_extra=''):
    """Full-frame BGRA overlay of an HTML body."""
    doc = f'<!doctype html><meta charset="utf-8">{FONTS}<style>{CSS}{css_extra}</style>{body}'
    return _chrome(doc)


def tag(label, colour='#3cceec'):
    return page(f'<div class="tag"><span class="dot" style="background:{colour}"></span>{esc(label)}</div>')


def lower(title, sub='', accent='#3cceec'):
    s = f'<div class="l2">{sub}</div>' if sub else ''
    return page(f'<div class="low" style="--acc:{accent}"><div class="l1">{esc(title)}</div>{s}</div>')


def legend(rows):
    """rows: (kind, colour, label) with kind 'sw' (swatch) or 'ring'."""
    items = []
    for kind, colour, label in rows:
        if kind == 'ring':
            items.append(f'<div><span class="ring" style="border-color:{colour}"></span>{esc(label)}</div>')
        else:
            items.append(f'<div><span class="sw" style="background:{colour}"></span>{esc(label)}</div>')
    return page(f'<div class="legend">{"".join(items)}</div>')


def card(kicker, title, sub='', metrics=(), foot=''):
    m = ''
    if metrics:
        cells = []
        for value, unit, label in metrics:
            u = f'<span class="mu">{esc(unit)}</span>' if unit else ''
            cells.append(f'<div><div class="mv">{esc(value)}{u}</div><div class="mk">{esc(label)}</div></div>')
        m = f'<div class="m">{"".join(cells)}</div>'
    s = f'<div class="s">{sub}</div>' if sub else ''
    f = f'<div class="f">{foot}</div>' if foot else ''
    return page(f'<div class="card"><div class="k">{esc(kicker)}</div><div class="t">{title}</div>{s}{m}{f}</div>')


def title(big, ver, sub):
    return page(f'<div class="title"><div class="big">{esc(big)}</div><div class="ver">{esc(ver)}</div>'
                f'<div class="sub">{esc(sub)}</div></div>')


class Atlas:
    """Monospace glyphs (JetBrains Mono) for text that changes every frame."""

    CHARS = '0123456789:.×x%/ msSIMGOALfRUNPEDGTabcdefghijklnopqrtuvwyz-·'

    def __init__(self, size=26, colour=(230, 237, 245)):
        self.size = size
        self.cell = int(round(size * 0.62)) + 2
        self.line = int(round(size * 1.45))
        css = CSS.replace('SIZE', str(size)).replace('CELL', str(self.cell)).replace('LINE', str(self.line))
        spans = ''.join(f'<span>{esc(c) if c != " " else "&nbsp;"}</span>' for c in self.CHARS)
        doc = f'<!doctype html><meta charset="utf-8">{FONTS}<style>{css}</style><div class="atlas">{spans}</div>'
        img = _chrome(doc, (self.cell * len(self.CHARS) + 8, self.line + 4))
        a = img[:self.line, :, 3].astype(np.float32) / 255
        self.glyphs = {c: a[:, i * self.cell:(i + 1) * self.cell] for i, c in enumerate(self.CHARS)}
        self.colour = np.array(colour, np.float32)

    def draw(self, frame, s, x, y, colour=None, align='left', alpha=1.0):
        """Draw s with its top-left (or top-right) at (x, y)."""
        col = self.colour if colour is None else np.array(colour, np.float32)
        w = self.cell * len(s)
        if align == 'right':
            x -= w
        for i, c in enumerate(s):
            g = self.glyphs.get(c)
            if g is None:
                continue
            x0 = x + i * self.cell
            sl = frame[y:y + g.shape[0], x0:x0 + g.shape[1]]
            a = g[:sl.shape[0], :sl.shape[1], None] * alpha
            sl[:] = (sl * (1 - a) + col * a).astype(frame.dtype)
        return w


def box(frame, x0, y0, x1, y1, alpha=0.72, colour=(17, 11, 8), border=(180, 150, 120), radius=6):
    """Rounded translucent panel."""
    sub = frame[y0:y1, x0:x1].astype(np.float32)
    mask = np.zeros(sub.shape[:2], np.uint8)
    cv2.rectangle(mask, (radius, 0), (x1 - x0 - radius, y1 - y0), 255, -1)
    cv2.rectangle(mask, (0, radius), (x1 - x0, y1 - y0 - radius), 255, -1)
    for cx, cy in ((radius, radius), (x1 - x0 - radius - 1, radius), (radius, y1 - y0 - radius - 1),
                   (x1 - x0 - radius - 1, y1 - y0 - radius - 1)):
        cv2.circle(mask, (cx, cy), radius, 255, -1)
    m = (mask.astype(np.float32) / 255)[..., None] * alpha
    sub = sub * (1 - m) + np.array(colour, np.float32) * m
    frame[y0:y1, x0:x1] = sub.astype(frame.dtype)


def over(frame, rgba, alpha=1.0):
    """Composite a full-frame BGRA overlay."""
    a = rgba[:, :, 3:4].astype(np.float32) / 255 * alpha
    frame[:] = (frame.astype(np.float32) * (1 - a) + rgba[:, :, :3].astype(np.float32) * a).astype(np.uint8)
    return frame
