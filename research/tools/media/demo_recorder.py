#!/usr/bin/env python3
"""Demo capture for launch videos (sim demo runs only, never gate runs).

Runs in astrobot-dev next to a mission. Writes, under --out:
  camera/<sim_ns>.jpg       front camera frames (every --camera-every-th frame)
  points/<sim_ns>.npy       SLAM-aligned LiDAR scans in the map frame, voxel-thinned, float16 xyz
  costmap/<sim_ns>.npz      terrain global costmap (every --costmap-period sim-s)
  events.jsonl              poses (SLAM base, GT), plan, goal, localization state, mission events
Small by design: no raw point clouds, no rosbag.
"""
import argparse
import json
import math
from pathlib import Path

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path as NavPath
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String

BASE_FROM_IMU = (0.264, 0.017, math.pi)


def stamp_ns(msg):
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Recorder(Node):
    def __init__(self, args):
        super().__init__("demo_recorder")
        self.out = Path(args.out)
        for d in ("camera", "points", "costmap"):
            (self.out / d).mkdir(parents=True, exist_ok=True)
        self.log = open(self.out / "events.jsonl", "a", buffering=1)
        self.args = args
        self.cam_n = 0
        self.pts_n = 0
        self.last_costmap = -1e9
        self.last_plan = -1e9
        self.create_subscription(Image, args.camera_topic, self.on_image, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, args.points_topic, self.on_points, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, args.costmap_topic, self.on_costmap, 2)
        self.create_subscription(PoseStamped, args.slam_pose_topic, self.on_slam, 50)
        self.create_subscription(PoseStamped, args.gt_pose_topic, self.on_gt, qos_profile_sensor_data)
        self.create_subscription(NavPath, args.plan_topic, self.on_plan, 10)
        self.create_subscription(PoseStamped, args.goal_topic, self.on_goal, 10)
        self.create_subscription(String, args.events_topic, self.on_event, 50)
        self.get_logger().info(f"recording to {self.out}")

    def write(self, kind, t, **kw):
        self.log.write(json.dumps(dict(kind=kind, t=round(t * 1e-9, 4), **kw)) + "\n")

    def on_image(self, msg):
        self.cam_n += 1
        if self.cam_n % self.args.camera_every:
            return
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, : msg.width * 3]
        img = img.reshape(msg.height, msg.width, 3)
        if msg.encoding.lower() == "rgb8":
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        cv2.imwrite(str(self.out / "camera" / f"{stamp_ns(msg)}.jpg"), img, [cv2.IMWRITE_JPEG_QUALITY, 90])

    def on_points(self, msg):
        self.pts_n += 1
        if self.pts_n % self.args.points_every:
            return
        xyz = point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z"), skip_nans=True)
        if xyz.size == 0:
            return
        v = self.args.voxel
        keys = np.floor(xyz / v).astype(np.int64)
        _, idx = np.unique(keys, axis=0, return_index=True)
        np.save(self.out / "points" / f"{stamp_ns(msg)}.npy", xyz[idx].astype(np.float16))
        if self.pts_n == self.args.points_every:
            self.write("points_frame", stamp_ns(msg), frame=msg.header.frame_id, n=int(len(idx)))

    def on_costmap(self, msg):
        t = stamp_ns(msg) * 1e-9
        if t - self.last_costmap < self.args.costmap_period:
            return
        self.last_costmap = t
        info = msg.info
        np.savez_compressed(self.out / "costmap" / f"{stamp_ns(msg)}.npz",
                            data=np.asarray(msg.data, np.int8).reshape(info.height, info.width),
                            res=info.resolution, ox=info.origin.position.x, oy=info.origin.position.y)

    def on_slam(self, msg):  # GLIM pose_corrected is the IMU frame: convert to base_link
        bx, by, byaw = BASE_FROM_IMU
        yb = yaw_of(msg.pose.orientation) - byaw
        c, s = math.cos(yb), math.sin(yb)
        p = msg.pose.position
        self.write("slam", stamp_ns(msg), x=round(p.x - (c * bx - s * by), 4), y=round(p.y - (s * bx + c * by), 4),
                   z=round(p.z, 4), yaw=round(yb, 4))

    def on_gt(self, msg):
        p = msg.pose.position
        self.write("gt", stamp_ns(msg), x=round(p.x, 4), y=round(p.y, 4), z=round(p.z, 4),
                   yaw=round(yaw_of(msg.pose.orientation), 4))

    def on_plan(self, msg):
        t = stamp_ns(msg) * 1e-9
        if t - self.last_plan < 0.5:
            return
        self.last_plan = t
        pts = [(round(ps.pose.position.x, 3), round(ps.pose.position.y, 3)) for ps in msg.poses[::3]]
        self.write("plan", stamp_ns(msg), frame=msg.header.frame_id, pts=pts)

    def on_goal(self, msg):
        p = msg.pose.position
        self.write("goal", stamp_ns(msg), x=p.x, y=p.y, yaw=yaw_of(msg.pose.orientation))

    def on_event(self, msg):
        try:
            ev = json.loads(msg.data)
        except ValueError:
            return
        t = ev.get("stamp", 0.0)
        self.write("event", int(t * 1e9), event=ev.get("event"), detail={k: ev[k] for k in ("kind", "goal_index")
                                                                          if k in ev})


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--camera-topic", default="/front_camera/mono/rgb")
    ap.add_argument("--points-topic", default="slam/aligned_points_corrected")
    ap.add_argument("--costmap-topic", default="terrain/global_costmap")
    ap.add_argument("--slam-pose-topic", default="slam/pose_corrected")
    ap.add_argument("--gt-pose-topic", default="/gt/base_link_pose")
    ap.add_argument("--plan-topic", default="plan")
    ap.add_argument("--goal-topic", default="exploration/selected_goal")
    ap.add_argument("--events-topic", default="exploration/events")
    ap.add_argument("--camera-every", type=int, default=1)
    ap.add_argument("--points-every", type=int, default=2)
    ap.add_argument("--voxel", type=float, default=0.05)
    ap.add_argument("--costmap-period", type=float, default=2.0)
    args, ros_args = ap.parse_known_args()
    rclpy.init(args=["--ros-args", "-r", "__ns:=/astrobot_0"] + [a for a in ros_args if a != "--ros-args"])
    node = Recorder(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.log.close()


if __name__ == "__main__":
    main()
