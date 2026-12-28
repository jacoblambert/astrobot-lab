#!/usr/bin/env python3
"""
The ground map of an online run, from its bag, in the format terrain_score.py reads.

Takes the newest groundmap/tiles message of every tile, ties the map frame to the world at the
estimator's first pose (position and heading, from /gt/base_link_pose) and writes prefix.json and
prefix.bin. Prints what groundmap/status reported over the run (memory, times, tiles waiting).

  groundmap_from_bag.py <bag> <prefix> [--namespace /astrobot_0]
"""
import argparse
import json

import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation


def reader(path, topics):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id=''),
           rosbag2_py.ConverterOptions('', ''))
    types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=topics))
    while r.has_next():
        topic, data, _ = r.read_next()
        yield topic, deserialize_message(data, types[topic])


def yaw_of(q):
    return Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler('zyx')[0]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('bag')
    parser.add_argument('prefix')
    parser.add_argument('--namespace', default='/astrobot_0')
    args = parser.parse_args()
    ns = args.namespace
    tiles, status, truth, first = {}, [], None, None
    world_from_map = None
    for topic, msg in reader(args.bag, [ns + '/groundmap/tiles', ns + '/groundmap/status',
                                        ns + '/lio/odom', '/gt/base_link_pose']):
        if topic == '/gt/base_link_pose':
            truth = msg.pose
        elif topic == ns + '/lio/odom':
            if first is None and truth is not None:
                # The map frame is level by itself: position and heading only.
                first = msg.pose.pose
                yaw = yaw_of(truth.orientation) - yaw_of(first.orientation)
                world_from_map = np.eye(4)
                world_from_map[:3, :3] = Rotation.from_euler('z', yaw).as_matrix()
                world_from_map[:3, 3] = (
                    np.array([truth.position.x, truth.position.y, truth.position.z]) -
                    world_from_map[:3, :3] @ np.array(
                        [first.position.x, first.position.y, first.position.z]))
        elif topic == ns + '/groundmap/tiles':
            tiles[(msg.tile_x, msg.tile_y)] = msg
        else:
            status.append(msg)
    if not tiles or world_from_map is None:
        raise SystemExit('no tiles or no first pose in the bag')
    any_tile = next(iter(tiles.values()))
    n, resolution = any_tile.width, float(any_tile.resolution)
    xs = [k[0] for k in tiles]
    ys = [k[1] for k in tiles]
    width, height = (max(xs) - min(xs) + 1) * n, (max(ys) - min(ys) + 1) * n
    layers = np.full((4, height, width), np.nan, dtype='<f4')
    layers[2:] = 0.0
    relief = np.zeros((height, width), dtype='<f4')
    for (tx, ty), msg in tiles.items():
        rows = slice((ty - min(ys)) * n, (ty - min(ys) + 1) * n)
        cols = slice((tx - min(xs)) * n, (tx - min(xs) + 1) * n)
        ground = np.array(msg.ground, dtype='<f4').reshape(n, n)
        layers[0, rows, cols] = ground
        layers[1, rows, cols] = np.array(msg.spread, dtype='<f4').reshape(n, n)
        layers[2, rows, cols] = np.isfinite(ground)
        relief[rows, cols] = np.array(msg.relief, dtype='<f4').reshape(n, n)
    layers.tofile(args.prefix + '.bin')
    relief.tofile(args.prefix + '.relief.bin')
    last = status[-1] if status else None
    meta = {
        'origin': [min(xs) * n * resolution, min(ys) * n * resolution],
        'resolution': resolution, 'width': int(width), 'height': int(height),
        'poses': 'online', 'layers': ['ground', 'spread', 'known', 'step'],
        'world_from_map': world_from_map.reshape(-1).tolist(), 'tiles': len(tiles),
        'map_bytes': int(max(s.bytes for s in status)) if status else 0,
        'patches': int(last.patches) if last else 0,
        'patches_dropped': int(last.patches_dropped) if last else 0,
        'revision': int(last.revision) if last else 0,
        'revisions_missed': int(last.revisions_missed) if last else 0,
        'returns_dropped': int(last.returns_dropped) if last else 0,
        'returns_used': int(last.returns_used) if last else 0,
        'add_ms_mean': float(np.mean([s.add_ms for s in status])) if status else 0.0,
        'add_ms_worst': float(np.max([s.add_ms for s in status])) if status else 0.0,
        'local_ms_mean': float(np.mean([s.local_ms for s in status])) if status else 0.0,
        'local_ms_worst': float(np.max([s.local_ms for s in status])) if status else 0.0,
        'tiles_ms_mean': float(np.mean([s.tiles_ms for s in status])) if status else 0.0,
        'tiles_ms_worst': float(np.max([s.tiles_ms for s in status])) if status else 0.0,
        'tiles_pending_worst': int(max(s.tiles_pending for s in status)) if status else 0,
        'status_messages': len(status),
    }
    json.dump(meta, open(args.prefix + '.json', 'w'), indent=1)
    print(json.dumps({k: v for k, v in meta.items() if k != 'world_from_map'}))


if __name__ == '__main__':
    main()
