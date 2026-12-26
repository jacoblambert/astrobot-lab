#!/usr/bin/env python3
"""Launch diagrams (Open Space Systems tokens): architecture (I2), open platform (I6),
co-funding flow (I6b) and roadmap (I7). Content follows docs/architecture.md and
research/docs/release_brief_0.1.md.

  research/tools/media/render_diagrams.py --out docs/media
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from render_run_figures import MONO, SANS, T, svg_open, text  # noqa: E402

DISPLAY = "'Space Grotesk', Inter, system-ui, sans-serif"


def box(s, x, y, w, h, title, lines=(), mono=(), accent=None, fill_opacity=0.55, title_size=18):
    stroke = accent or T["cyan_line"]
    s.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="12" fill="{T["panel"]}" '
             f'fill-opacity="{fill_opacity}" stroke="{stroke}" stroke-width="{1.5 if accent else 1}"/>')
    s.append(text(x + 20, y + 34, title, title_size, T["ivory"], SANS, 600))
    yy = y + 62
    for ln in lines:
        s.append(text(x + 20, yy, ln, 14, T["body"]))
        yy += 22
    for ln in mono:
        s.append(text(x + 20, yy, ln, 12, T["muted"], MONO, 500))
        yy += 20


def arrow(s, x1, y1, x2, y2, label=None, colour=None, dashed=False, label_dy=-10):
    c = colour or T["cyan"]
    dash = ' stroke-dasharray="5 5"' if dashed else ""
    s.append(f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" stroke="{c}" stroke-width="1.8"{dash} '
             'marker-end="url(#arrow)"/>')
    if label:
        s.append(text((x1 + x2) / 2, (y1 + y2) / 2 + label_dy, label, 12, T["muted"], MONO, 500, "middle"))


def defs(s):
    s.append('<defs><marker id="arrow" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" '
             f'orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" fill="{T["cyan"]}"/></marker></defs>')


def eyebrow(s, x, y, label, colour=None):
    s.append(text(x, y, label, 14, colour or T["teal"], spacing="0.25em"))


def architecture(out, w=1600, h=820):
    s = svg_open(w, h)
    defs(s)
    eyebrow(s, 48, 56, "ASTROBOT 0.1 · DATA FLOW")
    s.append(text(w - 48, 56, "ROS 2 JAZZY · SPACE ROS BASE IMAGE · C++ CORE", 11, T["muted"], anchor="end",
                  spacing="0.18em"))
    y, bh = 250, 190
    # simulator column
    box(s, 48, y - 40, 220, bh + 80, "Simulator", ["Isaac Sim + OmniLRS", "lunar yard, rocks,", "resources"],
        ["lidar_selected/*", "imu_physics, odom"], accent=T["hairline"], fill_opacity=0.25)
    s.append(text(68, y + bh + 70 - 40 + 30, "SIMULATION ONLY", 10, T["muted"], spacing="0.18em"))
    cols = [
        (330, "Localization", ["GLIM LiDAR-IMU SLAM", "anchored by a beacon fix,", "supervised restart"],
         ["astrobot_localization", "astrobot_glim_extensions"]),
        (610, "Terrain", ["layered height map", "from raw LiDAR returns,", "rocks and unknown space"],
         ["astrobot_terrain"]),
        (890, "Navigation", ["Nav2: Smac 2D planner,", "MPPI controller,", "velocity smoother"],
         ["config: astrobot_bringup"]),
        (1170, "Control", ["command mux: navigation,", "teleop, e-stop and", "localization permission"],
         ["astrobot_control"]),
    ]
    cw = 240
    for x, title, lines, mono in cols:
        box(s, x, y, cw, bh, title, lines, mono)
    arrow(s, 268, y + 70, 330, y + 70, None)
    s.append(f'<polyline points="268,{y + bh + 20} 660,{y + bh + 20} 660,{y + bh + 4}" fill="none" '
             f'stroke="{T["cyan"]}" stroke-width="1.8" marker-end="url(#arrow)"/>')
    s.append(text(299, y + 58, "points", 11, T["muted"], MONO, 500, "middle"))
    s.append(text(560, y + bh + 40, "native LiDAR chunks", 11, T["muted"], MONO, 500, "middle"))
    arrow(s, 330 + cw, y + 70, 610, y + 70, None)
    s.append(text(590, y + 58, "pose", 11, T["muted"], MONO, 500, "end"))
    arrow(s, 610 + cw, y + 95, 890, y + 95, None)
    s.append(text(870, y + 83, "costmaps", 11, T["muted"], MONO, 500, "end"))
    arrow(s, 890 + cw, y + 95, 1170, y + 95, None)
    s.append(text(1150, y + 83, "cmd_vel", 11, T["muted"], MONO, 500, "end"))
    # rover
    s.append(f'<rect x="{1440}" y="{y + 55}" width="112" height="80" rx="12" fill="none" '
             f'stroke="{T["ivory"]}" stroke-opacity="0.6"/>')
    s.append(text(1496, y + 101, "Rover", 16, T["ivory"], SANS, 600, "middle"))
    arrow(s, 1170 + cw, y + 95, 1440, y + 95)
    # mission manager above navigation
    mx, my = 610, 96
    box(s, mx, my, 520, 112, "Mission manager",
        ["goals, planner precheck, recovery, return home"],
        ["plugins: explore_radius · sample_return · teleop_click"], accent=T["cyan"])
    arrow(s, 1010, my + 112, 1010, y, None)
    s.append(text(1020, my + 132, "goals", 11, T["muted"], MONO, 500))
    arrow(s, 700, y, 700, my + 112, None)
    s.append(text(710, my + 132, "exploration map", 11, T["muted"], MONO, 500))
    # console
    box(s, 330, 560, 1080, 96, "Ops console",
        ["web console: maps, localization and terrain state, mission events, teleop goals"],
        ["astrobot_ui_backend · ui/astrobot-console"], accent=T["hairline"], fill_opacity=0.35)
    for x in (450, 730, 1010, 1290):
        s.append(f'<line x1="{x}" y1="{y + bh}" x2="{x}" y2="560" stroke="{T["cyan"]}" stroke-opacity="0.35" '
                 'stroke-dasharray="3 5"/>')
    s.append(text(48, 720, "Every box is a ROS 2 package behind a topic or action interface: replace one "
                  "without touching the others.", 16, T["body"]))
    s.append(text(48, 750, "Missions are pluginlib classes: a new mission is one class, one YAML file and "
                  "one plugin entry.", 16, T["body"]))
    s.append("</svg>")
    out.write_text("\n".join(s))


def platform(out, w=1600, h=760):
    s = svg_open(w, h)
    eyebrow(s, 48, 56, "ONE OPEN PLATFORM")
    x0, x1 = 48, w - 48
    # missions row
    teams = [("Team A", "prospecting rover"), ("Team B", "site survey"), ("Agency C", "science traverse"),
             ("University D", "field analog trials")]
    tw = (x1 - x0 - 3 * 16) / 4
    for i, (name, what) in enumerate(teams):
        x = x0 + i * (tw + 16)
        s.append(f'<rect x="{x:.1f}" y="96" width="{tw:.1f}" height="150" rx="12" fill="{T["panel"]}" '
                 f'fill-opacity="0.55" stroke="{T["cyan_line"]}"/>')
        s.append(text(x + 24, 134, name, 18, T["ivory"], SANS, 600))
        s.append(text(x + 24, 162, what, 15, T["body"]))
        s.append(text(x + 24, 206, "OWN ROBOT · SENSORS · MISSION", 10, T["muted"], spacing="0.18em"))
    s.append(text(x0, 290, "Each team keeps its hardware and its mission logic, as plugins and adapters.",
                  16, T["muted"]))
    # shared core
    s.append(f'<rect x="{x0}" y="320" width="{x1 - x0}" height="250" rx="16" fill="{T["panel"]}" '
             f'fill-opacity="0.8" stroke="{T["cyan"]}" stroke-width="1.5"/>')
    s.append(text(x0 + 32, 368, "Shared open core", 24, T["ivory"], SANS, 600))
    s.append(text(x0 + 32, 398, "Developed together, released to everyone under Apache-2.0.", 16, T["body"]))
    mods = [("Localization", "SLAM + absolute fixes"), ("Terrain", "rocks and unknown space"),
            ("Navigation", "plan and drive"), ("Mission manager", "goals and recovery"),
            ("Ops console", "operators and review")]
    mw = (x1 - x0 - 64 - 4 * 14) / 5
    for i, (name, what) in enumerate(mods):
        x = x0 + 32 + i * (mw + 14)
        s.append(f'<rect x="{x:.1f}" y="430" width="{mw:.1f}" height="110" rx="12" fill="{T["ground"]}" '
                 f'fill-opacity="0.6" stroke="{T["cyan_line"]}"/>')
        s.append(text(x + 20, 472, name, 17, T["ivory"], SANS, 600))
        s.append(text(x + 20, 500, what, 14, T["muted"]))
    # base
    s.append(f'<rect x="{x0}" y="590" width="{x1 - x0}" height="70" rx="12" fill="none" '
             f'stroke="{T["hairline"]}"/>')
    s.append(text(x0 + 32, 632, "ROS 2 · Space ROS · open interfaces and standards", 17, T["body"], SANS, 500))
    s.append(text(x0, 710, "No one can own the Moon (Outer Space Treaty, Article II). The software that drives "
                  "on it should be shared too.", 16, T["muted"]))
    s.append("</svg>")
    out.write_text("\n".join(s))


def funding(out, w=1600, h=480):
    s = svg_open(w, h)
    defs(s)
    eyebrow(s, 48, 56, "CO-FUNDED MISSIONS · SCOPING")
    steps = [("Members", ["companies, agencies,", "universities"]),
             ("Shared roadmap", ["features and field trials", "funded together"]),
             ("Open releases", ["every result lands", "in the open core"]),
             ("Missions", ["each member flies", "its own mission"])]
    bw, y = 330, 150
    gap = (w - 96 - 4 * bw) / 3
    for i, (title, lines) in enumerate(steps):
        x = 48 + i * (bw + gap)
        box(s, x, y, bw, 124, title, lines, accent=T["cyan"] if i == 2 else None, title_size=20)
        if i < 3:
            arrow(s, x + bw + 6, y + 75, x + bw + gap - 6, y + 75)
    # feedback loop
    s.append(f'<path d="M {48 + 3 * (bw + gap) + bw / 2} {y + 130} V {y + 210} H {48 + bw / 2} V {y + 134}" '
             f'fill="none" stroke="{T["cyan"]}" stroke-width="1.8" stroke-dasharray="5 5" marker-end="url(#arrow)"/>')
    s.append(text(w / 2, y + 202, "flight data and needs feed the next round", 13, T["muted"], MONO, 500,
                  "middle"))
    s.append(text(48, 430, "The cost of core autonomy is paid once and shared; each member adds only what "
                  "is specific to its robot and mission.", 17, T["body"]))
    s.append("</svg>")
    out.write_text("\n".join(s))


def roadmap(out, w=1600, h=440):
    s = svg_open(w, h)
    eyebrow(s, 48, 56, "ROADMAP")
    stages = [("0.1", "Simulation demo", "RELEASED", 100, "Six of six mission gates in a simulated lunar yard."),
              ("0.2", "Space ROS compliance", "DESIGN", 10, "Space ROS toolchain, linters and requirements."),
              ("Field", "Analog field trials", "SCOPING", 5, "A rover, a site on Earth and a surface beacon."),
              ("Mission", "First co-funded mission", "QUEUED", 0, "Members fund a shared lunar autonomy goal.")]
    cw = (w - 96 - 3 * 16) / 4
    for i, (tag, title, stage, pct, desc) in enumerate(stages):
        x = 48 + i * (cw + 16)
        s.append(f'<rect x="{x:.1f}" y="92" width="{cw:.1f}" height="290" rx="16" fill="{T["panel"]}" '
                 f'fill-opacity="0.55" stroke="{T["cyan_line"]}"/>')
        s.append(text(x + 24, 140, tag, 14, T["muted"], MONO, 500))
        s.append(text(x + 24, 182, title, 22, T["ivory"], SANS, 600))
        s.append(text(x + 24, 216, desc, 14, T["body"]))
        # badge
        bw = 14 + len(stage) * 9.6
        s.append(f'<rect x="{x + 24:.1f}" y="262" width="{bw:.1f}" height="24" rx="12" fill="#fabd2e1a" '
                 'stroke="#fabd2e59"/>')
        s.append(text(x + 24 + bw / 2, 278, stage, 10, T["gold"], anchor="middle", spacing="0.18em"))
        s.append(text(x + cw - 24, 280, f"{pct}%", 14, T["body"], MONO, 500, "end"))
        s.append(f'<rect x="{x + 24:.1f}" y="310" width="{cw - 48:.1f}" height="6" rx="3" fill="#ffffff1a"/>')
        if pct:
            s.append(f'<rect x="{x + 24:.1f}" y="310" width="{(cw - 48) * pct / 100:.1f}" height="6" rx="3" '
                     f'fill="{T["gold"]}"/>')
    s.append("</svg>")
    out.write_text("\n".join(s))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, default=Path(__file__).resolve().parents[3] / "docs/media")
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    architecture(args.out / "architecture.svg")
    platform(args.out / "platform.svg")
    funding(args.out / "cofunding.svg")
    roadmap(args.out / "roadmap.svg")
    print("wrote architecture.svg platform.svg cofunding.svg roadmap.svg")


if __name__ == "__main__":
    main()
