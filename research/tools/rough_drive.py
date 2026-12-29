#!/usr/bin/env python3
"""
Test drive over small rocks (simulation only: planned and steered on ground truth).

Reads the simulator's scene (natural_scene.json, clearance_tile.npz), then drives a tour that puts
a wheel over rocks standing between --low and --high above the ground, keeps the body clear of
every rock above --high, and returns to the start so the SLAM can close the loop. Commands go to
cmd_vel_teleop (the command mux gives teleop priority); launch the stack with start_mission:=false.

  rough_drive.py <sim dir> [--low 0.03] [--high 0.10] [--targets 25] [--speed 0.22] [--log out.jsonl]

A rock is skipped when it cannot be reached in a straight, clear line-up; when the rover makes no
progress for 25 s it backs off and goes to the next rock (logged as "stuck").
"""
import argparse
import heapq
import json
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node

CELL = 0.1
WHEEL_Y = 0.285
BODY = 0.45           # half width of the body plus a margin (m)


class Scene:
    def __init__(self, sim_dir, high, avoid=None):
        """Rocks above `high` are never touched; those above `avoid` only when they are the target."""
        tile = np.load(f'{sim_dir}/clearance_tile.npz')
        xy, z = tile['xy'], tile['z']
        self.origin = xy.min(axis=0) - CELL / 2
        index = np.floor((xy - self.origin) / CELL).astype(int)
        self.shape = tuple(index.max(axis=0)[::-1] + 1)
        ground = np.full(self.shape, np.nan)
        ground[index[:, 1], index[:, 0]] = z
        self.rocks = []
        self.boxes = {}
        self.count = np.zeros(self.shape, dtype=np.int32)
        blocked = np.zeros(self.shape, dtype=bool)
        edge = int(2.5 / CELL)
        blocked[:edge] = blocked[-edge:] = blocked[:, :edge] = blocked[:, -edge:] = True
        for obj in json.load(open(f'{sim_dir}/natural_scene.json'))['objects']:
            lo, hi = np.array(obj['minimum']), np.array(obj['maximum'])
            centre = (lo[:2] + hi[:2]) / 2
            c = np.floor((centre - self.origin) / CELL).astype(int)
            if not (0 <= c[0] < self.shape[1] and 0 <= c[1] < self.shape[0]):
                continue
            proud = float(hi[2] - ground[c[1], c[0]])
            self.rocks.append((centre, proud, float((hi[:2] - lo[:2]).max())))
            a = np.floor((lo[:2] - BODY - self.origin) / CELL).astype(int)
            b = np.ceil((hi[:2] + BODY - self.origin) / CELL).astype(int)
            a = np.maximum(a, 0)
            if proud > high:
                blocked[a[1]:b[1], a[0]:b[0]] = True
            elif avoid is not None and proud > avoid:
                self.boxes[len(self.rocks) - 1] = (slice(a[1], b[1]), slice(a[0], b[0]))
                self.count[a[1]:b[1], a[0]:b[0]] += 1
        self.hard = blocked
        self.target(None)

    def target(self, rock):
        """Block every rock to avoid except this one (None: all of them)."""
        count = self.count
        if rock in self.boxes:
            count = count.copy()
            count[self.boxes[rock]] -= 1
        self.blocked = self.hard | (count > 0)

    def cell(self, p):
        c = np.floor((np.asarray(p) - self.origin) / CELL).astype(int)
        return int(c[1]), int(c[0])

    def free(self, p):
        r, c = self.cell(p)
        return 0 <= r < self.shape[0] and 0 <= c < self.shape[1] and not self.blocked[r, c]

    def clear_line(self, a, b):
        n = max(2, int(np.linalg.norm(np.asarray(b) - a) / (CELL / 2)))
        return all(self.free(a + (np.asarray(b) - a) * i / n) for i in range(n + 1))

    def path(self, a, b):
        """A* on the grid (8-connected); waypoints in the world, or None."""
        start, goal = self.cell(a), self.cell(b)
        if self.blocked[goal]:
            return None
        self_blocked = self.blocked.copy()
        self_blocked[start] = False
        best = {start: 0.0}
        parent = {}
        heap = [(0.0, start)]
        while heap:
            _, cur = heapq.heappop(heap)
            if cur == goal:
                break
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    nxt = (cur[0] + dr, cur[1] + dc)
                    if (dr == 0 and dc == 0) or not (0 <= nxt[0] < self.shape[0] and 0 <= nxt[1] < self.shape[1]):
                        continue
                    if self_blocked[nxt]:
                        continue
                    cost = best[cur] + math.hypot(dr, dc)
                    if cost < best.get(nxt, 1e18):
                        best[nxt] = cost
                        parent[nxt] = cur
                        heapq.heappush(heap, (cost + math.hypot(goal[0] - nxt[0], goal[1] - nxt[1]), nxt))
        if goal not in parent and goal != start:
            return None
        cells = [goal]
        while cells[-1] != start:
            cells.append(parent[cells[-1]])
        points = [self.origin + (np.array([c, r]) + 0.5) * CELL for r, c in cells[::-1]]
        # Keep only the corners that a straight line cannot skip.
        out, i = [points[0]], 0
        while i < len(points) - 1:
            j = len(points) - 1
            while j > i + 1 and not self.clear_line(points[i], points[j]):
                j -= 1
            out.append(points[j])
            i = j
        return out[1:]


def plan(scene, start, low, high, count, reach, band=0.0, centre_every=0):
    """Greedy tour: line a wheel up on the nearest reachable rock of the wanted height.

    With `band` the rocks are taken in rising bands of that height (count split evenly), so the
    hardest come last; every `centre_every`-th rock passes under the middle of the body."""
    position, legs, used = np.array(start), [], set()
    side = 1.0
    bands = [(low, high)] if band <= 0 else [
        (a, min(a + band, high)) for a in np.arange(low, high - 1e-9, band)]
    quota = [count * (k + 1) // len(bands) for k in range(len(bands))]
    current = 0
    while len(legs) < count and current < len(bands):
        if len(legs) >= quota[current]:
            current += 1
            continue
        lo, hi = bands[current]
        centred = centre_every > 0 and len(legs) % centre_every == centre_every - 1
        order = sorted(
            (np.linalg.norm(r[0] - position), i) for i, r in enumerate(scene.rocks)
            if i not in used and lo <= r[1] <= hi and np.linalg.norm(r[0] - start) < reach)
        chosen = None
        for distance, i in order[:40]:
            centre, proud, width = scene.rocks[i]
            if distance < 1.5:
                continue
            scene.target(i)
            d = (centre - position) / distance
            n = np.array([-d[1], d[0]])
            # The body's line when a wheel, or the middle of the body, is on the rock.
            line = centre - (0.0 if centred else side * WHEEL_Y) * n
            before, after = line - 1.2 * d, line + 1.0 * d
            if not (scene.free(before) and scene.clear_line(before, after)):
                continue
            scene.target(None)
            if not scene.free(after):       # the next leg starts here
                continue
            scene.target(i)
            approach = scene.path(position, before)
            if approach is None:
                continue
            chosen = (i, approach + [after], proud)
            break
        scene.target(None)
        if chosen is None:
            current += 1
            quota = [max(q, len(legs)) for q in quota]
            continue
        i, waypoints, proud = chosen
        used.add(i)
        legs.append(dict(rock=i, proud=proud, xy=scene.rocks[i][0].tolist(), waypoints=waypoints,
                         line='centre' if centred else 'wheel'))
        position = waypoints[-1]
        side = -side
    scene.target(None)
    home = scene.path(position, start)
    return legs, (home or [np.array(start)])


class Driver(Node):
    def __init__(self, args):
        super().__init__('rough_drive')
        self.args = args
        self.pose = None
        self.create_subscription(PoseStamped, '/gt/base_link_pose', self.on_pose, 10)
        self.pub = self.create_publisher(Twist, f'{args.namespace}/cmd_vel_teleop', 10)
        self.log = open(args.log, 'w', buffering=1) if args.log else None
        self.queue, self.leg, self.progress = None, None, None
        self.backing_until = 0.0
        self.stuck_run, self.stuck_at = 0, None
        self.create_timer(0.05, self.step)

    def on_pose(self, msg):
        q, p = msg.pose.orientation, msg.pose.position
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        self.pose = (np.array([p.x, p.y]), yaw, stamp)

    def note(self, **event):
        self.get_logger().info(json.dumps(event))
        if self.log:
            self.log.write(json.dumps(event) + '\n')

    def step(self):
        if self.pose is None:
            return
        xy, yaw, now = self.pose
        if self.queue is None:
            scene = Scene(self.args.sim_dir, self.args.high, self.args.low)
            legs, home = plan(scene, xy, self.args.low, self.args.high, self.args.targets, self.args.reach,
                              self.args.band, self.args.centre_every)
            self.queue = []
            for leg in legs:
                for k, w in enumerate(leg['waypoints']):
                    self.queue.append((np.array(w), leg, k == len(leg['waypoints']) - 1))
            for w in home:
                self.queue.append((np.array(w), None, False))
            self.note(event='plan', t=now,
                      rocks=[(leg['rock'], round(leg['proud'], 3), leg['line']) for leg in legs],
                      waypoints=len(self.queue), start=xy.tolist())
            self.progress = (now, xy.copy())
        cmd = Twist()
        if now < self.backing_until:
            cmd.linear.x = -0.15
            self.pub.publish(cmd)
            return
        if not self.queue:
            self.pub.publish(cmd)
            if self.leg != 'done':
                self.leg = 'done'
                self.note(event='done', t=now, xy=xy.tolist())
            return
        target, leg, last = self.queue[0]
        delta = target - xy
        distance = float(np.linalg.norm(delta))
        if distance < 0.20:
            self.queue.pop(0)
            if last:
                self.stuck_run, self.stuck_at = 0, None
                self.note(event='crossed', t=now, rock=leg['rock'], proud=leg['proud'], xy=leg['xy'],
                          line=leg['line'])
            self.progress = (now, xy.copy())
            return
        if self.stuck_at is not None and np.linalg.norm(xy - self.stuck_at) > 1.5:
            self.stuck_run, self.stuck_at = 0, None      # freed: it drove away from where it stuck
        if np.linalg.norm(xy - self.progress[1]) > 0.3:
            self.progress = (now, xy.copy())
        elif now - self.progress[0] > 25.0:
            # No progress: back off, drop the waypoints of this rock.
            self.stuck_run += 1
            self.stuck_at = xy.copy() if self.stuck_at is None else self.stuck_at
            self.note(event='stuck', t=now, xy=xy.tolist(), target=target.tolist(),
                      rock=leg['rock'] if leg else None, proud=leg['proud'] if leg else None,
                      line=leg['line'] if leg else None, on_the_rock=bool(last),
                      in_a_row=self.stuck_run)
            # Drop the rest of this rock's waypoints (or, on the way home, the next one).
            self.queue.pop(0)
            while leg is not None and self.queue and self.queue[0][1] is leg:
                self.queue.pop(0)
            if self.stuck_run >= 4:
                self.queue = []     # wedged: backing off no longer frees the rover
                self.note(event='wedged', t=now, xy=xy.tolist())
            self.backing_until = now + 6.0
            self.progress = (now + 6.0, xy.copy())
            return
        error = (math.atan2(delta[1], delta[0]) - yaw + math.pi) % (2 * math.pi) - math.pi
        cmd.angular.z = float(np.clip(1.5 * error, -0.6, 0.6))
        cmd.linear.x = self.args.speed * max(0.0, 1.0 - abs(error) / 0.5) if abs(error) < 0.5 else 0.0
        self.pub.publish(cmd)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('sim_dir')
    parser.add_argument('--low', type=float, default=0.03)
    parser.add_argument('--high', type=float, default=0.10)
    parser.add_argument('--targets', type=int, default=25)
    parser.add_argument('--band', type=float, default=0.0, help='m: take rocks in rising bands')
    parser.add_argument('--centre-every', type=int, default=0,
                        help='every n-th rock passes under the middle of the body')
    parser.add_argument('--reach', type=float, default=12.0, help='m from the start')
    parser.add_argument('--speed', type=float, default=0.22)
    parser.add_argument('--namespace', default='/astrobot_0')
    parser.add_argument('--log')
    parser.add_argument('--plan-only', nargs=2, type=float, metavar=('X', 'Y'))
    args = parser.parse_args()
    if args.plan_only:
        scene = Scene(args.sim_dir, args.high, args.low)
        legs, home = plan(scene, np.array(args.plan_only), args.low, args.high, args.targets, args.reach,
                          args.band, args.centre_every)
        length, p = 0.0, np.array(args.plan_only)
        for w in [w for leg in legs for w in leg['waypoints']] + home:
            length += float(np.linalg.norm(np.array(w) - p))
            p = np.array(w)
        print(f'{len(legs)} rocks, {length:.0f} m; standing',
              [(round(leg['proud'], 2), leg['line'][0]) for leg in legs])
        return
    rclpy.init()
    rclpy.spin(Driver(args))


if __name__ == '__main__':
    main()
