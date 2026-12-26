#!/usr/bin/env python3
"""Send a fixed route of operator goals (teleop_click mission) one after another.

Each goal is published on teleop/goal once the previous one ends (goal_succeeded, goal_failed,
goal_aborted, goal_canceled or goal_timeout on exploration/events), or after --timeout sim-s.
Route coordinates are map-frame metres.

  demo_goals.py 48,44 40.5,48.8 34,44 30,34 40,30 40,38
"""
import argparse
import json
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import String

ENDS = {"goal_succeeded", "goal_failed", "goal_aborted", "goal_canceled", "goal_timeout", "goal_rejected"}


class Route(Node):
    def __init__(self, goals, timeout, start_delay):
        super().__init__("demo_goals")
        self.goals, self.timeout, self.i = goals, timeout, -1
        self.pub = self.create_publisher(PoseStamped, "teleop/goal", 10)
        self.create_subscription(String, "exploration/events", self.on_event, 50)
        self.sent_at = None
        self.ready_at = None
        self.start_delay = start_delay
        self.create_timer(1.0, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def send_next(self):
        self.i += 1
        if self.i >= len(self.goals):
            self.get_logger().info("route done")
            raise SystemExit
        x, y = self.goals[self.i]
        px, py = self.goals[self.i - 1] if self.i else (x - 1.0, y)
        msg = PoseStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = float(x), float(y)
        yaw = math.atan2(y - py, x - px)
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.pub.publish(msg)
        self.sent_at = self.now()
        self.get_logger().info(f"goal {self.i + 1}/{len(self.goals)} -> ({x}, {y})")

    def tick(self):
        t = self.now()
        if t <= 0:
            return
        if self.ready_at is None:
            self.ready_at = t
        if self.i < 0 and t - self.ready_at >= self.start_delay:
            self.send_next()
        elif self.sent_at is not None and t - self.sent_at > self.timeout:
            self.get_logger().warn("goal timed out here; next")
            self.send_next()

    def on_event(self, msg):
        try:
            ev = json.loads(msg.data)
        except ValueError:
            return
        if self.i >= 0 and ev.get("event") in ENDS:
            self.get_logger().info(f"goal {self.i + 1}: {ev.get('event')}")
            self.send_next()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("goals", nargs="+")
    ap.add_argument("--timeout", type=float, default=240.0)
    ap.add_argument("--start-delay", type=float, default=5.0, help="sim-s after the first clock tick")
    args, _ = ap.parse_known_args()
    goals = [tuple(float(v) for v in g.split(",")) for g in args.goals]
    rclpy.init(args=["--ros-args", "-r", "__ns:=/astrobot_0", "-p", "use_sim_time:=true"])
    node = Route(goals, args.timeout, args.start_delay)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass


if __name__ == "__main__":
    main()
