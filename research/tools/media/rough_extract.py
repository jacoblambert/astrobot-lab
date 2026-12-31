#!/usr/bin/env python3
"""
Extract what the rough-world video shows from a recorded drive (run in astrobot-dev).

  rough_extract.py <bag dir> <out dir> [--namespace /astrobot_0]

Writes: truth.npy (t x y z qx qy qz qw), sweeps.npz (per registered sweep kept: stamp, the
estimator's odometry pose, a sample of its points in the odometry frame), grids.npz (the
groundmap/local windows at 1 Hz: stamp, origin, ground and relief as float16, cost and reason),
status.json, nav.npz (paths followed, map <- odom over time, empty without them), events.jsonl
(exploration/events, when recorded).
"""
import argparse
import json
import os

import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation


def reader(path, topics):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in topics if t in types]))
    while r.has_next():
        topic, data, _ = r.read_next()
        yield topic, deserialize_message(data, types[topic])


def stamp(header):
    return header.stamp.sec + 1e-9 * header.stamp.nanosec


def pose7(p):
    return [p.position.x, p.position.y, p.position.z,
            p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('bag')
    parser.add_argument('out')
    parser.add_argument('--namespace', default='/astrobot_0')
    parser.add_argument('--points', type=int, default=1500, help='points kept per sweep')
    parser.add_argument('--sweep-stride', type=int, default=2)
    parser.add_argument('--grid-period', type=float, default=0.95, help='minimum s between kept grids')
    parser.add_argument('--grids-bag', help='take groundmap/* from this bag (a node rerun on the recording)')
    args = parser.parse_args()
    ns = args.namespace
    os.makedirs(args.out, exist_ok=True)
    rng = np.random.default_rng(0)
    truth, sweep_t, sweep_pose, sweep_points, sweep_count = [], [], [], [], []
    grid_t, grid_origin, grid_ground, grid_relief, grid_shape = [], [], [], [], None
    status, last_grid, n = [], -1e9, 0
    grid_cost, grid_reason = [], []
    path_t, path_xy, path_n, corr = [], [], [], []
    first = ['/gt/base_link_pose', ns + '/lio/registered_sweep', ns + '/follow_path/path',
             ns + '/lio/keyframe_correction', ns + '/exploration/events', ns + '/lio/status']
    events, lio = [], []
    ground = [ns + '/groundmap/local', ns + '/groundmap/status']
    import itertools
    stream = reader(args.bag, first + ground) if not args.grids_bag else itertools.chain(
        reader(args.bag, first), reader(args.grids_bag, ground))
    for topic, msg in stream:
        if topic == '/gt/base_link_pose':
            truth.append([stamp(msg.header)] + pose7(msg.pose))
        elif topic == ns + '/lio/registered_sweep':
            n += 1
            pose = pose7(msg.odom_from_body)
            sweep_t.append(stamp(msg.header))
            sweep_pose.append(pose)
            if n % args.sweep_stride:
                sweep_count.append(0)
                continue
            points = np.asarray(msg.points, dtype=np.float32).reshape(-1, 3)
            if len(points) > args.points:
                points = points[rng.choice(len(points), args.points, replace=False)]
            world = points @ Rotation.from_quat(pose[3:]).as_matrix().T.astype(np.float32) + \
                np.array(pose[:3], dtype=np.float32)
            sweep_points.append(world.astype(np.float32))
            sweep_count.append(len(world))
        elif topic == ns + '/groundmap/local':
            t = stamp(msg.header)
            if t - last_grid < args.grid_period:
                continue
            last_grid = t
            grid_shape = (msg.height, msg.width, float(msg.resolution))
            grid_t.append(t)
            grid_origin.append([msg.origin_x, msg.origin_y])
            grid_ground.append(np.asarray(msg.ground, dtype=np.float32).astype(np.float16))
            grid_relief.append(np.asarray(msg.relief, dtype=np.float32).astype(np.float16))
            grid_cost.append(np.frombuffer(bytes(msg.cost), np.uint8))
            grid_reason.append(np.frombuffer(bytes(msg.reason), np.uint8))
        elif topic == ns + '/follow_path/path':
            xy = np.array([[q.pose.position.x, q.pose.position.y] for q in msg.poses], np.float32)
            path_t.append(stamp(msg.header))
            path_xy.append(xy.reshape(-1, 2))
            path_n.append(len(xy))
        elif topic == ns + '/lio/keyframe_correction':
            corr.append([stamp(msg.header)] + pose7(msg.map_from_odom))
        elif topic == ns + '/lio/status':
            lio.append(dict(t=stamp(msg.header), state=int(msg.state), update_ms=float(msg.update_ms),
                            keyframes=int(msg.keyframes), closures=int(msg.closures_accepted),
                            rejected=int(msg.closures_rejected), matched=int(msg.matched_points)))
        elif topic == ns + '/exploration/events':
            try:
                events.append(json.loads(msg.data))
            except ValueError:
                pass
        elif topic == ns + '/groundmap/status':
            status.append(dict(t=stamp(msg.header), bytes=int(msg.bytes), patches=int(msg.patches),
                               add_ms=float(msg.add_ms), local_ms=float(msg.local_ms),
                               tiles_ms=float(msg.tiles_ms), revision=int(msg.revision)))
    np.save(os.path.join(args.out, 'truth.npy'), np.array(truth))
    np.savez(os.path.join(args.out, 'sweeps.npz'), t=np.array(sweep_t), pose=np.array(sweep_pose),
             count=np.array(sweep_count), points=np.concatenate(sweep_points))
    np.savez(os.path.join(args.out, 'grids.npz'), t=np.array(grid_t), origin=np.array(grid_origin),
             shape=np.array(grid_shape), ground=np.stack(grid_ground), relief=np.stack(grid_relief),
             cost=np.stack(grid_cost), reason=np.stack(grid_reason))
    np.savez(os.path.join(args.out, 'nav.npz'), path_t=np.array(path_t), path_n=np.array(path_n),
             path_xy=np.concatenate(path_xy) if path_xy else np.zeros((0, 2), np.float32),
             corrections=np.array(corr).reshape(-1, 8))
    json.dump(status, open(os.path.join(args.out, 'status.json'), 'w'))
    if lio:
        json.dump(lio, open(os.path.join(args.out, 'lio_status.json'), 'w'))
    if events:
        with open(os.path.join(args.out, 'events.jsonl'), 'w') as f:
            f.writelines(json.dumps(e) + '\n' for e in events)
    print(f'{len(truth)} truth poses, {len(sweep_t)} sweeps ({len(sweep_points)} kept), '
          f'{len(grid_t)} grids {grid_shape}, {len(status)} status')


if __name__ == '__main__':
    main()
