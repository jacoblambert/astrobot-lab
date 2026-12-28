#!/usr/bin/env python3
"""
Convert a fixture bag (research/tools/record_fixture_bag.sh) to the compact stream that
astrobot_lio's lio_replay reads, in sensor-time order.

Run in astrobot-dev: python3 research/tools/bag_to_fixture.py <bag dir> <output.alf>

Format (little endian): "ALF1", gravity, base_from_imu, base_from_lidar (x y z qx qy qz qw),
then records: tag 1 IMU (t, gyro, accel), tag 2 sweep (t_start, count, xyz f32, offsets f32),
tag 3 ground-truth base pose, tag 4 the 0.1 SLAM pose (IMU frame) (t, x y z qx qy qz qw).
"""
import argparse
import os
import struct
import sys

import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message

# FIXTURE_POINTS_TOPIC selects another LiDAR stream of the same point layout (the RTX LiDAR).
POINTS = os.environ.get('FIXTURE_POINTS_TOPIC', '/astrobot_0/lidar_selected/points')
IMU = '/astrobot_0/imu_physics'
GT = '/gt/base_link_pose'
REF = '/astrobot_0/slam/pose_corrected'
# config/robot.yaml of astrobot_bringup: base <- IMU is a half turn about z.
BASE_FROM_IMU = (0.2639997454584382, 0.017281134465747527, 0.26247012433535266, 0, 0, 1, 0)
BASE_FROM_LIDAR = (0.4, 0.0, 0.45, 0, 0, 0, 1)
GRAVITY = 1.62


def reader(path, topics):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id=''),
           rosbag2_py.ConverterOptions('', ''))
    types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=topics))
    while r.has_next():
        topic, data, _ = r.read_next()
        yield topic, deserialize_message(data, types[topic])


def seconds(stamp):
    return stamp.sec + 1e-9 * stamp.nanosec


def pose_record(tag, msg):
    pose = msg.pose
    while hasattr(pose, 'pose'):
        pose = pose.pose
    p, q = pose.position, pose.orientation
    return seconds(msg.header.stamp), struct.pack(
        '<B8d', tag, seconds(msg.header.stamp), p.x, p.y, p.z, q.x, q.y, q.z, q.w)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('bag')
    parser.add_argument('output')
    args = parser.parse_args()

    small = []   # (time, bytes): IMU and poses, all in memory
    for topic, msg in reader(args.bag, [IMU, GT, REF]):
        if topic == IMU:
            w, a = msg.angular_velocity, msg.linear_acceleration
            t = seconds(msg.header.stamp)
            small.append((t, struct.pack('<B7d', 1, t, w.x, w.y, w.z, a.x, a.y, a.z)))
        else:
            small.append(pose_record(3 if topic == GT else 4, msg))
    small.sort(key=lambda item: item[0])
    counts = {1: 0, 3: 0, 4: 0}
    for _, record in small:
        counts[record[0]] += 1

    sweeps = points = 0
    next_small = 0
    last_start = -1.0
    with open(args.output, 'wb') as out:
        out.write(b'ALF1' + struct.pack('<d7d7d', GRAVITY, *BASE_FROM_IMU, *BASE_FROM_LIDAR))
        for _, msg in reader(args.bag, [POINTS]):
            fields = {f.name: (f.offset, f.datatype) for f in msg.fields}
            if fields.get('time', (0, 0))[1] != 8 or fields['x'][1] != 7:
                sys.exit(f'unexpected point layout: {fields}')
            count = msg.width * msg.height
            raw = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(count, msg.point_step)
            xyz = np.ascontiguousarray(raw[:, fields['x'][0]:fields['x'][0] + 12]).view('<f4')
            time = np.ascontiguousarray(
                raw[:, fields['time'][0]:fields['time'][0] + 8]).view('<f8')[:, 0]
            keep = np.isfinite(xyz).all(axis=1) & np.isfinite(time)
            xyz, time = xyz[keep], time[keep].astype('<f4')
            start = seconds(msg.header.stamp)
            if start <= last_start or len(time) == 0:
                continue
            last_start = start
            end = start + float(time.max())
            while next_small < len(small) and small[next_small][0] <= end + 1e-9:
                out.write(small[next_small][1])
                next_small += 1
            out.write(struct.pack('<BdI', 2, start, len(time)))
            out.write(xyz.astype('<f4').tobytes())
            out.write(time.tobytes())
            sweeps += 1
            points += len(time)
        for _, record in small[next_small:]:
            out.write(record)
    print(f'{args.output}: {sweeps} sweeps ({points // max(1, sweeps)} points each), '
          f'{counts[1]} IMU, {counts[3]} ground truth, {counts[4]} reference poses')


if __name__ == '__main__':
    main()
