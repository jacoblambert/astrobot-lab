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

#include "astrobot_groundmap/cost.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace astrobot_groundmap
{

namespace
{

/// 0 at `from`, 1 at `to`, linear between.
double ramp(double value, double from, double to)
{
  return std::clamp((value - from) / (to - from), 0.0, 1.0);
}

}  // namespace

CostEstimator::CostEstimator(const CostConfig & config)
: config_(config)
{
  const CostConfig & c = config_;
  const bool valid = c.step_free > 0.0 && c.step_lethal > c.step_free && c.drop_lethal > 0.0 &&
    c.slope_free >= 0.0 && c.slope_lethal > c.slope_free &&
    c.roughness_free >= 0.0 && c.roughness_full > c.roughness_free &&
    c.drop_reach >= 0.0 && c.flank >= 0.0 && c.cost_max > 0 && c.cost_max < kCostLethal;
  if (!valid) {
    throw std::invalid_argument("astrobot_groundmap: invalid cost configuration");
  }
}

void CostEstimator::estimate(
  const Ground * ground, int width, int height, double resolution,
  uint8_t * cost, uint8_t * reason)
{
  const CostConfig & c = config_;
  const size_t count = static_cast<size_t>(width) * static_cast<size_t>(height);
  hazard_.assign(count, 0);
  // Each cell from its own estimate.
  for (size_t i = 0; i < count; ++i) {
    const Ground & g = ground[i];
    if (std::isnan(g.ground)) {
      cost[i] = kCostUnknown;
      reason[i] = static_cast<uint8_t>(Reason::kUnknown);
      continue;
    }
    const double slope = std::hypot(g.slope_x, g.slope_y);
    if (g.relief >= c.step_lethal) {
      cost[i] = kCostLethal;
      reason[i] = static_cast<uint8_t>(Reason::kStep);
      hazard_[i] = 1;
    } else if (slope >= c.slope_lethal) {
      cost[i] = kCostLethal;
      reason[i] = static_cast<uint8_t>(Reason::kSlope);
    } else {
      const double step = ramp(g.relief, c.step_free, c.step_lethal);
      const double terms = std::max(
        {step, ramp(slope, c.slope_free, c.slope_lethal),
          ramp(g.roughness, c.roughness_free, c.roughness_full)});
      cost[i] = static_cast<uint8_t>(std::lround(terms * c.cost_max));
      reason[i] = static_cast<uint8_t>(step > 0.0 ? Reason::kLow : Reason::kGround);
    }
  }
  // Drops: the ground of a cell near by lies more than a step lower. Both cells are lethal: the
  // upper one is the edge, the lower one the foot of it.
  const int reach = static_cast<int>(std::floor(c.drop_reach / resolution + 1e-9));
  for (int row = 0; row < height && reach > 0; ++row) {
    for (int column = 0; column < width; ++column) {
      const size_t i = static_cast<size_t>(row) * width + column;
      if (std::isnan(ground[i].ground)) {continue;}
      // Half of the neighbourhood: each pair is looked at once.
      for (int dr = 0; dr <= reach; ++dr) {
        for (int dc = (dr == 0 ? 1 : -reach); dc <= reach; ++dc) {
          const int r = row + dr, k = column + dc;
          if (r >= height || k < 0 || k >= width) {continue;}
          const size_t j = static_cast<size_t>(r) * width + k;
          if (std::isnan(ground[j].ground)) {continue;}
          if (std::abs(ground[i].ground - ground[j].ground) > c.drop_lethal) {
            for (size_t cell : {i, j}) {
              if (cost[cell] != kCostLethal) {
                cost[cell] = kCostLethal;
                reason[cell] = static_cast<uint8_t>(Reason::kDrop);
              }
              hazard_[cell] = 1;
            }
          }
        }
      }
    }
  }
  // The unseen side of a step or a drop: unknown cells beside it.
  const int flank = static_cast<int>(std::floor(c.flank / resolution + 1e-9));
  for (int row = 0; row < height && flank > 0; ++row) {
    for (int column = 0; column < width; ++column) {
      const size_t i = static_cast<size_t>(row) * width + column;
      if (!hazard_[i]) {continue;}
      for (int r = std::max(0, row - flank); r <= std::min(height - 1, row + flank); ++r) {
        for (int k = std::max(0, column - flank); k <= std::min(width - 1, column + flank); ++k) {
          const size_t j = static_cast<size_t>(r) * width + k;
          if (cost[j] == kCostUnknown) {
            cost[j] = kCostLethal;
            reason[j] = static_cast<uint8_t>(Reason::kFlank);
          }
        }
      }
    }
  }
}

}  // namespace astrobot_groundmap
