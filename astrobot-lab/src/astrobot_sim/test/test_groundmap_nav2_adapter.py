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

import numpy as np
from astrobot_sim.groundmap_nav2_adapter import Mosaic


def tile(value, width=64, height=64):
    return np.full(width * height, value, dtype=np.uint8)


def test_tiles_land_where_they_belong_and_keep_their_values():
    mosaic = Mosaic(half_extent=10.0, resolution=0.1, body_radius=0.45)
    cost = tile(0)
    cost[5 * 64 + 7] = 100          # row 5, column 7 of the tile
    cost[6 * 64 + 7] = 60
    cost[0] = 255
    mosaic.paste(-6.4, 0.0, 64, 64, cost)
    costs = mosaic.costs()
    assert costs.shape == (200, 200)
    assert costs[100 + 5, 36 + 7] == 100
    assert costs[100 + 6, 36 + 7] == 60
    assert costs[100, 36] == -1
    assert costs[99, 36] == -1      # nothing pasted there
    classes = mosaic.classes()
    assert classes[105, 43] == 100 and classes[106, 43] == 20
    assert classes[101, 37] == 0 and classes[100, 36] == -1


def test_a_tile_seen_again_replaces_what_was_there():
    mosaic = Mosaic(10.0, 0.1, 0.45)
    mosaic.paste(0.0, 0.0, 64, 64, tile(100))
    mosaic.paste(0.0, 0.0, 64, 64, tile(0))
    assert (mosaic.costs()[100:164, 100:164] == 0).all()


def test_tiles_beyond_the_mosaic_are_counted_not_kept():
    mosaic = Mosaic(10.0, 0.1, 0.45)
    mosaic.paste(6.4, 6.4, 64, 64, tile(0))       # half inside
    mosaic.paste(64.0, 0.0, 64, 64, tile(0))      # outside
    assert mosaic.clipped == 2
    assert (mosaic.costs()[164:, 164:] == 0).all()


def test_unknown_under_the_body_is_free_and_only_there():
    mosaic = Mosaic(10.0, 0.1, 0.45)
    lethal = tile(255)
    lethal[32 * 64 + 34] = 100      # a known obstacle under the body stays one
    mosaic.paste(0.0, 0.0, 64, 64, lethal)
    mosaic.stand(3.2, 3.2)
    costs = mosaic.costs()
    assert costs[132, 132] == 0 and costs[132, 135] == 0
    assert costs[132, 134] == 100
    assert costs[132, 138] == -1    # 0.65 m away


def test_the_window_follows_the_rover_and_is_unknown_beyond_the_mosaic():
    mosaic = Mosaic(10.0, 0.1, 0.45)
    mosaic.paste(0.0, 0.0, 64, 64, tile(30))
    ox, oy, values = mosaic.window(mosaic.costs(), 1.0, 1.0, 6.0)
    assert values.shape == (60, 60)
    assert abs(ox + 2.0) < 1e-9 and abs(oy + 2.0) < 1e-9
    assert values[25, 25] == 30 and values[10, 10] == -1
    _, _, edge = mosaic.window(mosaic.costs(), 9.9, 9.9, 6.0)
    assert (edge[31:, :] == -1).all()


def test_ground_near_a_lethal_cell_is_raised_for_nav2_only():
    mosaic = Mosaic(10.0, 0.1, 0.45, taper_radius=1.0)
    cost = tile(0)
    cost[32 * 64 + 32] = 100
    cost[32 * 64 + 40] = 255
    mosaic.paste(0.0, 0.0, 64, 64, cost)
    costs = mosaic.costs()
    assert costs[132, 132] == 100
    assert costs[132, 133] == 90 and costs[132, 137] == 50
    assert costs[132, 142] == 0 and costs[132, 143] == 0
    assert costs[132, 140] == -1            # unknown is not raised
    assert mosaic.classes()[132, 133] == 0  # the exploration map has no taper
    assert mosaic.plain()[132, 133] == 0
