# Copyright 2026 Jacob Lambert
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""
Temporary adapter: the 0.2 ground map's cost tiles as the three maps the 0.1 stack reads.

Nav2 (planner, controller) and the 0.1 exploration read `nav_msgs/OccupancyGrid` maps in the map
frame; astrobot_groundmap publishes `GroundGrid` tiles. This node keeps a mosaic of the tiles and
publishes

  terrain/global_costmap    the mosaic: -1 unknown, 0..99 cost, 100 lethal
  terrain/local_costmap     the window of the mosaic around the rover
  terrain/exploration_map   classes: -1 unknown, 0 ground, 20 costly ground, 100 obstacle

It adds two rules of its own, both for Nav2. Unknown cells the rover's body has stood on are
free (the LiDAR does not see under the rover). Known ground near a lethal cell is raised by the
taper the 0.1 terrain maps carried (99 at the obstacle, 0 at `taper_radius`): the Nav2 tuning
of 0.1 keeps its distance from rocks through it, and without it MPPI drives up to a rock until
no trajectory is free. The exploration classes carry no taper.
It goes when astrobot_planning and astrobot_control read GroundGrid themselves.
"""

import array

import numpy as np
import rclpy
from scipy import ndimage
from astrobot_interfaces.msg import GroundGrid
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import QoSProfile
from tf2_ros import Buffer, TransformException, TransformListener

UNKNOWN = 255
LETHAL = 100


class Mosaic:
    """Cost tiles pasted on a fixed grid of the map frame, centred on its origin."""

    def __init__(self, half_extent, resolution, body_radius, costly_class_from=50,
                 taper_radius=0.0):
        self.resolution = resolution
        self.cells = int(round(2.0 * half_extent / resolution))
        self.origin = -half_extent
        self.cost = np.full((self.cells, self.cells), UNKNOWN, dtype=np.uint8)
        self.stood = np.zeros((self.cells, self.cells), dtype=bool)
        self.body_cells = int(np.ceil(body_radius / resolution))
        self.body_radius = body_radius
        self.costly_class_from = costly_class_from
        self.clipped = 0
        self.taper_radius = taper_radius
        self._costs = None          # cached until a tile or the rover's stand changes it

    def paste(self, origin_x, origin_y, width, height, cost):
        """Put one tile in; what falls outside the mosaic is counted, not kept."""
        tile = np.asarray(cost, dtype=np.uint8).reshape(height, width)
        column = int(round((origin_x - self.origin) / self.resolution))
        row = int(round((origin_y - self.origin) / self.resolution))
        r0, c0 = max(row, 0), max(column, 0)
        r1, c1 = min(row + height, self.cells), min(column + width, self.cells)
        if r1 <= r0 or c1 <= c0:
            self.clipped += 1
            return
        if (r1 - r0, c1 - c0) != (height, width):
            self.clipped += 1
        self.cost[r0:r1, c0:c1] = tile[r0 - row:r1 - row, c0 - column:c1 - column]
        self._costs = None

    def stand(self, x, y):
        """Remember that the rover's body stood at (x, y)."""
        column = int(np.floor((x - self.origin) / self.resolution))
        row = int(np.floor((y - self.origin) / self.resolution))
        n = self.body_cells
        r0, c0 = max(row - n, 0), max(column - n, 0)
        r1, c1 = min(row + n + 1, self.cells), min(column + n + 1, self.cells)
        if r1 <= r0 or c1 <= c0:
            return
        rows, columns = np.mgrid[r0:r1, c0:c1]
        cx = self.origin + (columns + 0.5) * self.resolution
        cy = self.origin + (rows + 0.5) * self.resolution
        stood = np.hypot(cx - x, cy - y) <= self.body_radius
        if (stood & ~self.stood[r0:r1, c0:c1]).any():
            self.stood[r0:r1, c0:c1] |= stood
            self._costs = None

    def plain(self):
        """The mosaic as OccupancyGrid values (int8): -1 unknown, 0..99, 100 lethal."""
        out = np.where(self.cost == UNKNOWN, -1, np.minimum(self.cost, LETHAL)).astype(np.int8)
        out[(self.cost == UNKNOWN) & self.stood] = 0
        return out

    def costs(self):
        """`plain` with known ground raised near lethal cells (the 0.1 taper), for Nav2."""
        if self._costs is not None:
            return self._costs
        out = self.plain()
        lethal = out >= LETHAL
        if self.taper_radius > 0.0 and lethal.any():
            distance = ndimage.distance_transform_edt(~lethal) * self.resolution
            taper = np.ceil(99.0 * np.clip(1.0 - distance / self.taper_radius, 0.0, 1.0))
            raised = (out >= 0) & ~lethal
            out[raised] = np.maximum(out[raised], taper[raised]).astype(np.int8)
        self._costs = out
        return out

    def classes(self):
        """The 0.1 exploration classes: -1 unknown, 0 ground, 20 costly ground, 100 obstacle."""
        costs = self.plain()
        out = np.zeros_like(costs)
        out[costs < 0] = -1
        out[(costs >= self.costly_class_from) & (costs < LETHAL)] = 20
        out[costs >= LETHAL] = 100
        return out

    def window(self, grid, x, y, size):
        """(origin x, origin y, values) of the size x size m window of `grid` around (x, y)."""
        n = int(round(size / self.resolution))
        column = int(np.floor((x - self.origin) / self.resolution)) - n // 2
        row = int(np.floor((y - self.origin) / self.resolution)) - n // 2
        out = np.full((n, n), -1, dtype=np.int8)
        r0, c0 = max(row, 0), max(column, 0)
        r1, c1 = min(row + n, self.cells), min(column + n, self.cells)
        if r1 > r0 and c1 > c0:
            out[r0 - row:r1 - row, c0 - column:c1 - column] = grid[r0:r1, c0:c1]
        return (self.origin + column * self.resolution, self.origin + row * self.resolution, out)


class GroundmapNav2Adapter(Node):

    def __init__(self):
        super().__init__('groundmap_nav2_adapter')
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        self.local_size = self.declare_parameter('local_size', 6.0).value
        self.mosaic = Mosaic(
            self.declare_parameter('mosaic_half_extent_m', 30.0).value,
            self.declare_parameter('resolution', 0.1).value,
            self.declare_parameter('body_radius', 0.45).value,
            taper_radius=self.declare_parameter('taper_radius', 1.0).value)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.pose = None
        self.warned = 0
        self.local_pub = self.create_publisher(OccupancyGrid, 'terrain/local_costmap', 1)
        self.global_pub = self.create_publisher(OccupancyGrid, 'terrain/global_costmap', 1)
        self.explore_pub = self.create_publisher(OccupancyGrid, 'terrain/exploration_map', 1)
        self.create_subscription(GroundGrid, 'groundmap/tiles', self.on_tile, QoSProfile(depth=256))
        self.create_timer(1.0 / self.declare_parameter('local_rate', 5.0).value, self.on_local)
        self.create_timer(1.0 / self.declare_parameter('global_rate', 1.0).value, self.on_global)

    def on_tile(self, msg):
        if msg.kind != GroundGrid.TILE or abs(msg.resolution - self.mosaic.resolution) > 1e-6:
            return
        self.mosaic.paste(msg.origin_x, msg.origin_y, msg.width, msg.height, msg.cost)
        if self.mosaic.clipped > self.warned:
            self.warned = self.mosaic.clipped
            self.get_logger().warn(
                f'{self.warned} tiles reach beyond the mosaic (mosaic_half_extent_m): clipped',
                throttle_duration_sec=30.0)

    def locate(self):
        try:
            t = self.buffer.lookup_transform(self.map_frame, self.base_frame, rclpy.time.Time())
        except TransformException:
            return self.pose
        self.pose = (t.transform.translation.x, t.transform.translation.y)
        self.mosaic.stand(*self.pose)
        return self.pose

    def message(self, origin_x, origin_y, values):
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.info.resolution = self.mosaic.resolution
        msg.info.height, msg.info.width = values.shape
        msg.info.origin.position.x = float(origin_x)
        msg.info.origin.position.y = float(origin_y)
        msg.info.origin.orientation.w = 1.0
        # An array of the message's own type is taken as it is (a list is checked item by item).
        msg.data = array.array('b', values.astype(np.int8).tobytes())
        return msg

    def on_local(self):
        pose = self.locate()
        if pose is None:
            return
        self.local_pub.publish(self.message(
            *self.mosaic.window(self.mosaic.costs(), pose[0], pose[1], self.local_size)))

    def on_global(self):
        self.locate()
        origin = self.mosaic.origin
        self.global_pub.publish(self.message(origin, origin, self.mosaic.costs()))
        self.explore_pub.publish(self.message(origin, origin, self.mosaic.classes()))


def main():
    rclpy.init()
    node = GroundmapNav2Adapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
