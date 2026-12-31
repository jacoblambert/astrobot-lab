// Copyright 2026 Jacob Lambert
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef ASTROBOT_GROUNDMAP__GROUND_ESTIMATE_HPP_
#define ASTROBOT_GROUNDMAP__GROUND_ESTIMATE_HPP_

#include <cstddef>
#include <vector>

#include "astrobot_groundmap/ground_map.hpp"

namespace astrobot_groundmap
{

struct GroundConfig
{
  /// The ground around a cell is a plane. It is first found over `radius`, wider than what
  /// stands on the ground, so that a rock cannot pass for it; then refitted over `fine_radius`
  /// where enough ground is known that near, so that it follows mounds and hollows.
  double radius{1.0};          ///< m
  double fine_radius{0.5};     ///< m
  int iterations{4};           ///< the last one is the fine one
  /// A cell above the ground found so far counts less the higher it stands, and not at all
  /// from three times this, m. Cells below keep their full weight: the ground is under what
  /// stands on it, never above a return.
  double above{0.03};
  double thin{0.02};           ///< m; a thicker cell (an edge, a rock's side) counts less
  double weight_cap{1.0};      ///< a cell seen this much counts as one cell, less seen as less
  double min_support{12.0};    ///< cells of ground needed around a cell to give it a ground
  /// Relief is measured from the local plane, not from the cell's own ground: a low flat rock
  /// is a thin cell near the plane, and from its own height it would stand on itself.
  bool relief_from_plane{true};
};

/// The ground at one cell of a composed map. `ground` is NaN where there is too little around.
struct Ground
{
  /// m, map frame: the cell's own height where it is ground (thin, on the local plane), else
  /// the local plane at its centre.
  float ground{0.0f};
  float slope_x{0.0f};     ///< dz/dx and dz/dy of that plane
  float slope_y{0.0f};
  float roughness{0.0f};   ///< m, spread of the ground cells around about the plane
  /// m, what stands above the fitted plane in the cell (0 if unseen): the mean of its returns
  /// plus twice their spread, capped by its highest return. Stable under sensor noise.
  float relief{0.0f};
  float support{0.0f};     ///< cells of ground that made the plane
};

/// Ground under a composed map: at every cell a plane fitted to the cells around it, found by
/// reweighting so that what stands above the ground (rocks) stops lifting it. Works on sums
/// over windows, so its cost does not grow with the radius.
class GroundEstimator
{
public:
  explicit GroundEstimator(const GroundConfig & config);

  /// `cells`: width x height, row-major, as GroundMap::compose gives them. `out`: same shape.
  void estimate(
    const Composed * cells, int width, int height, double resolution, Ground * out);

  const GroundConfig & config() const {return config_;}

private:
  GroundConfig config_;
  std::vector<double> sums_;     ///< summed-area tables, reused between calls
  std::vector<float> weights_;
};

}  // namespace astrobot_groundmap

#endif  // ASTROBOT_GROUNDMAP__GROUND_ESTIMATE_HPP_
