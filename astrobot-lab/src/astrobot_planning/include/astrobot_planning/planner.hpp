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

#ifndef ASTROBOT_PLANNING__PLANNER_HPP_
#define ASTROBOT_PLANNING__PLANNER_HPP_

#include <cstdint>
#include <unordered_map>
#include <utility>
#include <vector>

namespace astrobot_planning
{

constexpr uint8_t kLethal = 100;    ///< GroundGrid.COST_LETHAL
constexpr uint8_t kUnknown = 255;   ///< GroundGrid.COST_UNKNOWN

struct PlannerConfig
{
  double resolution{0.10};       ///< cell size of the cost tiles, m
  int tile_cells{64};            ///< side of a stored tile, cells
  int max_tiles{1024};           ///< stored tiles (4 KiB each); the farthest is let go beyond
  /// No path cell lies nearer than this to a lethal cell: the rover's circumscribed radius, so
  /// the padded footprint is clear at any heading.
  double clearance{0.74};
  double soft_radius{1.20};      ///< the cost of being near a lethal cell falls to zero here
  double soft_weight{3.0};       ///< extra cost per metre driven at the clearance limit
  double cost_weight{3.0};       ///< extra cost per metre driven on a cell of cost 100
  double unknown_weight{1.0};    ///< extra cost per metre driven through unknown cells
  bool allow_unknown{true};      ///< unknown cells can be planned through
  double goal_tolerance{0.35};   ///< a path to a blocked goal may end this far from it, m
  double margin{8.0};            ///< the search window reaches this far beyond start and goal
  double max_window{80.0};       ///< longest side of a search window, m
  int max_expansions{400000};    ///< bound on the work of one call
  double spacing{0.10};          ///< distance between the points of the returned path, m
  int max_points{4096};          ///< capacity of a returned path
};

enum class PlanCode : uint8_t
{
  kOk = 0,
  kStartBlocked = 1,   ///< the start cell is lethal or outside the window
  kGoalBlocked = 2,    ///< no cell within the goal tolerance can be stood on
  kNoPath = 3,         ///< the goal cannot be reached from the start
  kTooFar = 4,         ///< start and goal do not fit one search window
  kBudget = 5          ///< the expansion budget ran out
};

struct Point
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct PlanStats
{
  PlanCode code{PlanCode::kNoPath};
  double length{0.0};            ///< m
  double cost{0.0};              ///< length plus every weighted extra
  double unknown_fraction{0.0};  ///< share of the path's cells that are unknown
  double min_clearance{0.0};     ///< nearest lethal cell along the path, m (soft_radius at most)
  double max_cell_cost{0.0};     ///< highest known cell cost along the path
  int expansions{0};
  double start_clearance{0.0};   ///< nearest lethal cell at the start, m (soft_radius at most)
};

/// The cost tiles of the ground map, kept under a fixed ceiling.
class CostField
{
public:
  explicit CostField(const PlannerConfig & config);

  /// Store a block of cells whose lower-left corner is at (x, y) in the map frame.
  void paste(double x, double y, int width, int height, const uint8_t * cost);
  /// The cost of the cell with these indices (cell i covers [i, i + 1) * resolution).
  uint8_t at(int ix, int iy) const;
  void clear();
  int tiles() const {return static_cast<int>(index_.size());}

private:
  static int64_t key(int tx, int ty)
  {
    return (static_cast<int64_t>(tx) << 32) ^ static_cast<int64_t>(static_cast<uint32_t>(ty));
  }
  int slot_for(int tx, int ty, int near_tx, int near_ty);

  PlannerConfig config_;
  std::vector<uint8_t> cells_;
  std::vector<int> tile_x_;
  std::vector<int> tile_y_;
  std::vector<int> free_;
  std::unordered_map<int64_t, int> index_;
};

/// Index of the first point of `path` in [from, to) that lies nearer than `clearance` to a
/// lethal cell of the field, or -1 when none does.
int first_blocked(
  const CostField & field, const PlannerConfig & config, const std::vector<Point> & path,
  int from, int to, double clearance);

/// A* over a window of the cost field. Every buffer is sized at construction.
class Planner
{
public:
  explicit Planner(const PlannerConfig & config);

  /// Plan from start to goal (map frame). The path is valid until the next call.
  PlanStats plan(const CostField & field, const Point & start, const Point & goal);
  const std::vector<Point> & path() const {return path_;}
  const PlannerConfig & config() const {return config_;}

private:
  bool free_to_stand(int cell) const;
  bool can_enter(int from, int to) const;
  float extra(int cell) const;
  float sight(int a, int b, float budget) const;

  PlannerConfig config_;
  int side_{0};                  ///< longest window side, cells
  int width_{0};
  int height_{0};
  std::vector<uint8_t> cost_;
  std::vector<float> near_;      ///< distance to the nearest lethal cell, m (capped)
  float floor_{0.0F};            ///< clearance the start already has, the least a path may take
  std::vector<float> scratch_;
  std::vector<float> g_;
  std::vector<int> parent_;
  std::vector<uint8_t> state_;
  std::vector<std::pair<float, int>> heap_;
  std::vector<int> cells_;
  std::vector<int> kept_;
  std::vector<int> v_;
  std::vector<float> z_;
  std::vector<Point> path_;
};

}  // namespace astrobot_planning

#endif  // ASTROBOT_PLANNING__PLANNER_HPP_
