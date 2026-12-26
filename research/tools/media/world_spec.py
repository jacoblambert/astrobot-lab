#!/usr/bin/env python3
"""Build a render_world.py spec from a headless capture and its run (goal times in camera sim time).

  world_spec.py <run dir> <cam dir> <out.json> [--disc R] [--cells SIZE] [--centers "x,y,s,a;..."] [--trail]

Times: goal events carry mission elapsed seconds; raw exploration events carry both elapsed_sec and stamp (ROS sim
time, the clock of record/gt_base.tum). That clock is aligned to the camera's sim clock by matching the GT trail to
the rover poses stored with the camera frames (offset ~0). Goals are converted map -> world
(map = world + MAP_OFFSET).
"""
import argparse
import json
import math
from pathlib import Path

import numpy as np

MAP_OFFSET = (20.0, 20.0)
HOME = (19.875, 18.133)


def tum(path):
    rows = [l.split() for l in Path(path).read_text().splitlines() if l.strip() and not l.startswith('#')]
    return np.array([[float(r[0]), float(r[1]), float(r[2])] for r in rows])


def align(gt, frames):
    """Offset c with frame_t = eval_t + c, from the rover track (least squares over candidate offsets)."""
    ft = np.array([f['t'] for f in frames if f.get('rover')])
    fp = np.array([f['rover'][:2] for f in frames if f.get('rover')])
    moving = np.hypot(*(fp - fp[0]).T) > 0.3
    if not moving.any():
        return 0.0
    best = (math.inf, 0.0)
    for c in np.arange(-200, 200, 0.1):
        x = np.interp(ft[moving] - c, gt[:, 0], gt[:, 1])
        y = np.interp(ft[moving] - c, gt[:, 0], gt[:, 2])
        e = np.mean(np.hypot(x - fp[moving, 0], y - fp[moving, 1]))
        if e < best[0]:
            best = (e, c)
    print(f'clock offset frame_t = eval_t + {best[1]:.1f} s (mean track error {best[0]:.3f} m)')
    return best[1]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run')
    ap.add_argument('cam')
    ap.add_argument('out')
    ap.add_argument('--disc', type=float, default=0)
    ap.add_argument('--cells', type=float, default=0)
    ap.add_argument('--centers', default='')
    ap.add_argument('--threshold', type=float, default=0.75)
    ap.add_argument('--trail', action='store_true')
    ap.add_argument('--no-past-goals', action='store_true')
    a = ap.parse_args()
    run, cam = Path(a.run), Path(a.cam)
    frames = [json.loads(l) for l in (cam / 'frames.jsonl').read_text().splitlines() if l.strip()]
    gt = tum(run / 'record/gt_base.tum')
    c = align(gt, frames)
    raw = [json.loads(l) for l in (run / 'record/raw_exploration_events.jsonl').read_text().splitlines() if l.strip()]
    k = np.median([e['stamp'] - e['elapsed_sec'] for e in raw if e.get('stamp') is not None and e.get('elapsed_sec') is not None])
    to_t = lambda el: None if el is None else el + k + c  # noqa: E731
    goals = []
    for e in (json.loads(l) for l in (run / 'record/goal_events.jsonl').read_text().splitlines() if l.strip()):
        p = e.get('pose') or {}
        if 'x' not in p or e.get('sent_elapsed_sec') is None:
            continue
        end = e.get('result_elapsed_sec') or e.get('cancel_elapsed_sec')
        goals.append(dict(x=p['x'] - MAP_OFFSET[0], y=p['y'] - MAP_OFFSET[1], t_sent=to_t(e['sent_elapsed_sec']),
                          t_end=to_t(end) if end is not None else 1e9, ok=e.get('failure_class') == 'success',
                          kind=e.get('kind'), result=e.get('result_event')))
    spec = dict(scene=str(run / 'sim'), home=list(HOME), goals=goals, trail=a.trail, past_goals=not a.no_past_goals, clock_offset=c, elapsed_to_sim=float(k))
    if a.disc:
        spec['disc'] = dict(center=list(HOME), radius=a.disc)
    if a.cells:
        # the evaluator's FixedCoverage grid: width = ceil(2R / cell), origin = home - width * cell / 2
        r = a.disc or 8.0
        wcells = math.ceil(2 * r / a.cells)
        spec['cells'] = dict(size=a.cells, origin=[HOME[0] - wcells * a.cells / 2, HOME[1] - wcells * a.cells / 2], radius=r)
    if a.centers:
        spec['resource'] = dict(centers=[[float(v) for v in s.split(',')] for s in a.centers.split(';')], threshold=a.threshold)
    Path(a.out).write_text(json.dumps(spec, indent=1))
    print(f'{len(goals)} goals ->', a.out)
    for g in goals:
        print(f"  {g['kind']:>12} ({g['x']:.1f}, {g['y']:.1f}) sent {g['t_sent']:.1f} end {g['t_end']:.1f} {g['result']}")


if __name__ == '__main__':
    main()
