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

#ifndef ASTROBOT_GROUNDMAP__COST_HPP_
#define ASTROBOT_GROUNDMAP__COST_HPP_

#include <cstdint>
#include <vector>

#include "astrobot_groundmap/ground_estimate.hpp"

namespace astrobot_groundmap
{

/// Why a cell costs what it costs. The values are those of GroundGrid.msg.
enum class Reason : uint8_t
{
  kUnknown = 0,   ///< no ground estimate
  kGround = 1,    ///< ground: free, or costly by its slope and roughness
  kLow = 2,       ///< something low stands in it: costly, can be driven over
  kStep = 3,      ///< lethal: what stands in it is higher than the body clears
  kSlope = 4,     ///< lethal: the ground is steeper than the rover takes
  kDrop = 5,      ///< lethal: the ground falls by more than a step to a cell near it
  kFlank = 6      ///< lethal: unknown beside a step or a drop (its unseen side)
};

constexpr uint8_t kCostLethal = 100;
constexpr uint8_t kCostUnknown = 255;

struct CostConfig
{
  /// What stands lower than this above the ground costs nothing, m. It sits above the map's
  /// noise on open ground: 0.04 m on noiseless LiDAR, 0.05 m at 10 mm of range noise.
  double step_free{0.05};
  /// What stands this high or higher is lethal, m, as the map measures it. The rover's body
  /// passed over rocks of 0.132 m and high-centred on 0.145 m (rough world, 2026-12-28). The
  /// map's height of a rock is good to 0.012 m (standard deviation, worst 0.03 m low, 103
  /// rocks of 0.05-0.25 m, 2026-12-29), so 0.07 m keeps five deviations under the body.
  double step_lethal{0.07};
  double slope_free{0.176};     ///< tan of the slope under which the ground costs nothing (10 deg)
  double slope_lethal{0.268};   ///< tan of the steepest ground the rover takes (15 deg)
  double roughness_free{0.01};  ///< m
  double roughness_full{0.05};  ///< m; ground this rough costs `cost_max`, never more
  /// The ground falling by more than `drop_lethal` between two cells within `drop_reach` is a
  /// drop, m. Not the step limit: a slope under `slope_lethal` falls 0.067 m over the reach.
  double drop_lethal{0.10};
  double drop_reach{0.25};
  /// Unknown cells within this of a step or a drop are its unseen side, m.
  double flank{0.20};
  int cost_max{90};             ///< highest cost of a cell that is not lethal (under 100)
};

/// Cost of driving over each cell of a ground estimate: a pure function of the estimate, so a
/// map recomposed after a correction, or from more evidence, is costed afresh (nothing a cell
/// once was is kept). 0 free .. cost_max costly, 100 lethal, 255 unknown.
class CostEstimator
{
public:
  explicit CostEstimator(const CostConfig & config);

  /// `ground`: width x height, row-major, as GroundEstimator::estimate gives them.
  void estimate(
    const Ground * ground, int width, int height, double resolution,
    uint8_t * cost, uint8_t * reason);

  const CostConfig & config() const {return config_;}

private:
  CostConfig config_;
  std::vector<uint8_t> hazard_;
};

}  // namespace astrobot_groundmap

#endif  // ASTROBOT_GROUNDMAP__COST_HPP_
