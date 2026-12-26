#!/usr/bin/env python3
"""How watchable a run is (demo selection only, not a gate metric).

  run_quality.py <run dir> [<run dir> ...]

From record/gt_base.tum and record/goal_events.jsonl:
  reversals   episodes of driving backwards for at least 0.3 m (body-frame velocity < 0)
  spins       episodes turning in place by at least 120 degrees (speed < 0.05 m/s)
  stops       pauses of at least 3 s sim time between moving stretches
  recoveries  Nav2 recoveries summed over goals; failed goals; mean path efficiency (executed / straight)
  wiggle      heading changes summed over the path divided by its length (rad/m; smooth driving is low)
"""
import json
import math
import sys
from pathlib import Path


def load_tum(path):
    rows = []
    for line in Path(path).read_text().splitlines():
        if not line.strip() or line.startswith('#'):
            continue
        t, x, y, z, qx, qy, qz, qw = map(float, line.split()[:8])
        yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        rows.append((t, x, y, yaw))
    return rows


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def motion(rows, dt=0.5):
    """Resample at dt and return (t, x, y, yaw, v_body, yaw_rate)."""
    out, j = [], 0
    t = rows[0][0]
    while t <= rows[-1][0]:
        while j + 1 < len(rows) and rows[j + 1][0] <= t:
            j += 1
        out.append(rows[j])
        t += dt
    res = []
    for a, b in zip(out, out[1:]):
        dx, dy = b[1] - a[1], b[2] - a[2]
        v = (dx * math.cos(a[3]) + dy * math.sin(a[3])) / dt
        res.append((a[0], a[1], a[2], a[3], v, wrap(b[3] - a[3]) / dt))
    return res, dt


def quality(run):
    run = Path(run)
    rows = load_tum(run / 'record/gt_base.tum')
    m, dt = motion(rows)
    reversals = spins = stops = 0
    back = 0.0
    turn = 0.0
    still = 0.0
    moved_since_stop = False
    length = turning = 0.0
    for t, x, y, yaw, v, w in m:
        step = abs(v) * dt
        length += step
        if v < -0.03:
            back += step
        else:
            if back >= 0.3:
                reversals += 1
            back = 0.0
        if abs(v) < 0.05:
            turn += w * dt
            still += dt
        else:
            if abs(turn) >= math.radians(120):
                spins += 1
            turn = 0.0
            if still >= 3.0 and moved_since_stop:
                stops += 1
            still = 0.0
            moved_since_stop = True
            turning += abs(w) * dt
    ev = [json.loads(l) for l in (run / 'record/goal_events.jsonl').read_text().splitlines() if l.strip()]
    rec = sum((e.get('last_feedback') or {}).get('recoveries', 0) or 0 for e in ev)
    failed = sum(1 for e in ev if e.get('failure_class') not in (None, 'success'))
    eff = [e['path_efficiency_ratio'] for e in ev if e.get('path_efficiency_ratio')]
    res = json.loads((run / 'result.json').read_text()) if (run / 'result.json').exists() else {}
    return dict(run=run.name, passed=res.get('passed'), sim_s=round(rows[-1][0] - rows[0][0]), length_m=round(length, 1),
                goals=len(ev), failed=failed, recoveries=rec, reversals=reversals, spins=spins, stops=stops,
                eff=round(sum(eff) / len(eff), 2) if eff else None, wiggle=round(turning / max(length, 1e-6), 2))


def main():
    keys = None
    for run in sys.argv[1:]:
        try:
            q = quality(run)
        except FileNotFoundError as e:
            print(f'{run}: missing {e.filename}')
            continue
        if keys is None:
            keys = list(q)
            print(' '.join(f'{k:>10}' for k in keys[1:]), ' run')
        print(' '.join(f'{str(q[k]):>10}' for k in keys[1:]), ' ', q['run'])


if __name__ == '__main__':
    main()
