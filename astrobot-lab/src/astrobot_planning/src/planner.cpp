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

#include "astrobot_planning/planner.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

namespace astrobot_planning
{

namespace
{

constexpr float kFar = 1.0e9F;

void check(const PlannerConfig & c)
{
  const bool ok = c.resolution > 0.0 && c.tile_cells > 0 && c.max_tiles > 0 &&
    c.clearance >= 0.0 && c.soft_radius >= c.clearance && c.soft_weight >= 0.0 &&
    c.cost_weight >= 0.0 && c.unknown_weight >= 0.0 && c.goal_tolerance >= 0.0 &&
    c.margin > c.soft_radius && c.max_window > 2.0 * c.margin && c.max_expansions > 0 &&
    c.spacing > 0.0 && c.max_points > 2;
  if (!ok) {
    throw std::invalid_argument("astrobot_planning: invalid planner configuration");
  }
}

int floor_div(int a, int b)
{
  return a >= 0 ? a / b : -((-a + b - 1) / b);
}

}  // namespace

CostField::CostField(const PlannerConfig & config)
: config_(config)
{
  check(config_);
  const size_t tile = static_cast<size_t>(config_.tile_cells) * config_.tile_cells;
  cells_.assign(tile * config_.max_tiles, kUnknown);
  tile_x_.assign(config_.max_tiles, 0);
  tile_y_.assign(config_.max_tiles, 0);
  free_.reserve(config_.max_tiles);
  index_.reserve(2 * static_cast<size_t>(config_.max_tiles));
  clear();
}

void CostField::clear()
{
  index_.clear();
  free_.clear();
  for (int i = config_.max_tiles - 1; i >= 0; --i) {
    free_.push_back(i);
  }
}

int CostField::slot_for(int tx, int ty, int near_tx, int near_ty)
{
  const auto found = index_.find(key(tx, ty));
  if (found != index_.end()) {
    return found->second;
  }
  int slot = -1;
  if (!free_.empty()) {
    slot = free_.back();
    free_.pop_back();
  } else {
    // At the ceiling: the tile farthest from the one being written is let go.
    int64_t worst = -1;
    for (const auto & item : index_) {
      const int64_t dx = tile_x_[item.second] - near_tx;
      const int64_t dy = tile_y_[item.second] - near_ty;
      if (dx * dx + dy * dy > worst) {
        worst = dx * dx + dy * dy;
        slot = item.second;
      }
    }
    index_.erase(key(tile_x_[slot], tile_y_[slot]));
  }
  const size_t tile = static_cast<size_t>(config_.tile_cells) * config_.tile_cells;
  std::fill_n(cells_.begin() + static_cast<std::ptrdiff_t>(slot * tile), tile, kUnknown);
  tile_x_[slot] = tx;
  tile_y_[slot] = ty;
  index_.emplace(key(tx, ty), slot);
  return slot;
}

void CostField::paste(double x, double y, int width, int height, const uint8_t * cost)
{
  const int n = config_.tile_cells;
  const int ix0 = static_cast<int>(std::lround(x / config_.resolution));
  const int iy0 = static_cast<int>(std::lround(y / config_.resolution));
  const int near_tx = floor_div(ix0, n);
  const int near_ty = floor_div(iy0, n);
  int tx = 0;
  int ty = 0;
  int slot = -1;
  for (int r = 0; r < height; ++r) {
    for (int c = 0; c < width; ++c) {
      const int ix = ix0 + c;
      const int iy = iy0 + r;
      const int cx = floor_div(ix, n);
      const int cy = floor_div(iy, n);
      if (slot < 0 || cx != tx || cy != ty) {
        tx = cx;
        ty = cy;
        slot = slot_for(tx, ty, near_tx, near_ty);
      }
      const size_t at = static_cast<size_t>(slot) * n * n +
        static_cast<size_t>(iy - ty * n) * n + static_cast<size_t>(ix - tx * n);
      cells_[at] = cost[static_cast<size_t>(r) * width + c];
    }
  }
}

uint8_t CostField::at(int ix, int iy) const
{
  const int n = config_.tile_cells;
  const int tx = floor_div(ix, n);
  const int ty = floor_div(iy, n);
  const auto found = index_.find(key(tx, ty));
  if (found == index_.end()) {
    return kUnknown;
  }
  return cells_[static_cast<size_t>(found->second) * n * n +
           static_cast<size_t>(iy - ty * n) * n + static_cast<size_t>(ix - tx * n)];
}

Planner::Planner(const PlannerConfig & config)
: config_(config)
{
  check(config_);
  side_ = static_cast<int>(std::ceil(config_.max_window / config_.resolution));
  const size_t cells = static_cast<size_t>(side_) * side_;
  cost_.resize(cells);
  near_.resize(cells);
  scratch_.resize(cells);
  g_.resize(cells);
  parent_.resize(cells);
  state_.resize(cells);
  heap_.reserve(cells);
  cells_.reserve(cells);
  kept_.reserve(cells);
  v_.resize(side_ + 1);
  z_.resize(side_ + 2);
  path_.reserve(config_.max_points);
}

bool Planner::free_to_stand(int cell) const
{
  if (cost_[cell] >= kLethal && cost_[cell] != kUnknown) {return false;}
  if (cost_[cell] == kUnknown && !config_.allow_unknown) {return false;}
  return near_[cell] >= static_cast<float>(config_.clearance);
}

// Inside the clearance of a lethal cell (a start beside a rock) the only moves are those that
// keep the clearance the rover already has where it stands: a path leaves that band and never
// enters it. (Asking for moves that never come nearer, cell by cell, left the rover without a
// way out of about 3 % of the places it can stand beside rocks.)
bool Planner::can_enter(int from, int to) const
{
  if (cost_[to] >= kLethal && cost_[to] != kUnknown) {return false;}
  if (cost_[to] == kUnknown && !config_.allow_unknown) {return false;}
  const float clearance = static_cast<float>(config_.clearance);
  return near_[to] >= clearance || (near_[from] < clearance && near_[to] >= floor_);
}

// The extra cost of one metre driven on a cell, beyond the metre itself.
float Planner::extra(int cell) const
{
  float out = 0.0F;
  if (cost_[cell] == kUnknown) {
    out += static_cast<float>(config_.unknown_weight);
  } else {
    out += static_cast<float>(config_.cost_weight) * static_cast<float>(cost_[cell]) / 100.0F;
  }
  const float soft = static_cast<float>(config_.soft_radius);
  const float clearance = static_cast<float>(config_.clearance);
  if (near_[cell] < soft) {
    const float band = std::max(soft - clearance, 1.0e-3F);
    out += static_cast<float>(config_.soft_weight) *
      std::min(1.0F, (soft - near_[cell]) / band);
    if (near_[cell] < clearance) {
      out += 10.0F;  // leaving the band is the only reason to be in it
    }
  }
  return out;
}

// The cost of the straight segment between two cells, or more than `budget` when a cell under it
// cannot be entered or the budget is passed.
float Planner::sight(int a, int b, float budget) const
{
  const int ax = a % width_;
  const int ay = a / width_;
  const int bx = b % width_;
  const int by = b / width_;
  const int steps = 2 * std::max(std::abs(bx - ax), std::abs(by - ay));
  if (steps == 0) {return 0.0F;}
  const float length = std::hypot(static_cast<float>(bx - ax), static_cast<float>(by - ay)) *
    static_cast<float>(config_.resolution);
  const float piece = length / static_cast<float>(steps);
  float total = 0.0F;
  int previous = a;
  for (int i = 1; i <= steps; ++i) {
    const float t = static_cast<float>(i) / static_cast<float>(steps);
    const int x = static_cast<int>(std::lround(static_cast<float>(ax) + t * (bx - ax)));
    const int y = static_cast<int>(std::lround(static_cast<float>(ay) + t * (by - ay)));
    const int cell = y * width_ + x;
    if (cell != previous && !can_enter(previous, cell)) {return kFar;}
    total += piece * (1.0F + extra(cell));
    if (total > budget) {return kFar;}
    previous = cell;
  }
  return total;
}

PlanStats Planner::plan(const CostField & field, const Point & start, const Point & goal)
{
  PlanStats stats;
  path_.clear();
  const double res = config_.resolution;
  const auto index = [res](double v) {return static_cast<int>(std::floor(v / res));};
  const int margin = static_cast<int>(std::ceil(config_.margin / res));
  const int x0 = std::min(index(start.x), index(goal.x)) - margin;
  const int y0 = std::min(index(start.y), index(goal.y)) - margin;
  width_ = std::max(index(start.x), index(goal.x)) + margin + 1 - x0;
  height_ = std::max(index(start.y), index(goal.y)) + margin + 1 - y0;
  if (width_ > side_ || height_ > side_) {
    stats.code = PlanCode::kTooFar;
    return stats;
  }
  const int cells = width_ * height_;

  // The window's cost, and the squared distance to the nearest lethal cell (two passes of the
  // exact one-dimensional transform).
  for (int y = 0; y < height_; ++y) {
    for (int x = 0; x < width_; ++x) {
      const uint8_t c = field.at(x0 + x, y0 + y);
      cost_[y * width_ + x] = c;
      scratch_[y * width_ + x] = (c >= kLethal && c != kUnknown) ? 0.0F : kFar;
    }
  }
  const auto transform = [this](const float * f, float * d, int n, int stride) {
    const auto meet = [f, stride](int q, int p) {
      return ((f[q * stride] + static_cast<float>(q) * q) -
             (f[p * stride] + static_cast<float>(p) * p)) / (2.0F * (q - p));
    };
    int k = 0;
    v_[0] = 0;
    z_[0] = -std::numeric_limits<float>::max();
    z_[1] = std::numeric_limits<float>::max();
    for (int q = 1; q < n; ++q) {
      float s = meet(q, v_[k]);
      while (s <= z_[k]) {
        --k;
        s = meet(q, v_[k]);
      }
      ++k;
      v_[k] = q;
      z_[k] = s;
      z_[k + 1] = std::numeric_limits<float>::max();
    }
    k = 0;
    for (int q = 0; q < n; ++q) {
      while (z_[k + 1] < static_cast<float>(q)) {++k;}
      const int p = v_[k];
      d[q * stride] = static_cast<float>(q - p) * (q - p) + f[p * stride];
    }
  };
  for (int x = 0; x < width_; ++x) {
    transform(&scratch_[x], &near_[x], height_, width_);
  }
  for (int y = 0; y < height_; ++y) {
    transform(&near_[y * width_], &scratch_[y * width_], width_, 1);
  }
  const float soft = static_cast<float>(config_.soft_radius);
  for (int i = 0; i < cells; ++i) {
    near_[i] = std::min(soft, std::sqrt(scratch_[i]) * static_cast<float>(res));
  }

  const int sx = index(start.x) - x0;
  const int sy = index(start.y) - y0;
  const int gx = index(goal.x) - x0;
  const int gy = index(goal.y) - y0;
  const int start_cell = sy * width_ + sx;
  floor_ = near_[start_cell];
  stats.start_clearance = static_cast<double>(floor_);
  if (cost_[start_cell] >= kLethal && cost_[start_cell] != kUnknown) {
    stats.code = PlanCode::kStartBlocked;
    return stats;
  }
  // The goal: its own cell when the rover can stand there, otherwise the nearest cells within
  // the tolerance that it can stand on.
  const int reach = static_cast<int>(std::floor(config_.goal_tolerance / res));
  int nearest = reach * reach + 1;
  for (int dy = -reach; dy <= reach; ++dy) {
    for (int dx = -reach; dx <= reach; ++dx) {
      const int d2 = dx * dx + dy * dy;
      if (d2 < nearest && free_to_stand((gy + dy) * width_ + gx + dx)) {nearest = d2;}
    }
  }
  if (nearest > reach * reach) {
    stats.code = PlanCode::kGoalBlocked;
    return stats;
  }

  std::fill_n(g_.begin(), cells, kFar);
  std::fill_n(state_.begin(), cells, 0);
  heap_.clear();
  const auto heuristic = [gx, gy, res](int x, int y) {
    const int dx = std::abs(x - gx);
    const int dy = std::abs(y - gy);
    return static_cast<float>(res) *
           (static_cast<float>(std::max(dx, dy)) + 0.41421356F * std::min(dx, dy));
  };
  g_[start_cell] = 0.0F;
  parent_[start_cell] = -1;
  heap_.emplace_back(heuristic(sx, sy), start_cell);
  const int nx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
  const int ny[8] = {0, 0, 1, -1, 1, -1, 1, -1};
  int found = -1;
  while (!heap_.empty()) {
    std::pop_heap(heap_.begin(), heap_.end(), std::greater<>());
    const int cell = heap_.back().second;
    heap_.pop_back();
    if (state_[cell] != 0) {continue;}
    state_[cell] = 1;
    const int x = cell % width_;
    const int y = cell / width_;
    if ((x - gx) * (x - gx) + (y - gy) * (y - gy) <= nearest && free_to_stand(cell)) {
      found = cell;
      break;
    }
    if (++stats.expansions > config_.max_expansions) {
      stats.code = PlanCode::kBudget;
      return stats;
    }
    for (int k = 0; k < 8; ++k) {
      const int px = x + nx[k];
      const int py = y + ny[k];
      if (px < 0 || py < 0 || px >= width_ || py >= height_) {continue;}
      const int next = py * width_ + px;
      if (state_[next] != 0 || !can_enter(cell, next)) {continue;}
      if (k >= 4) {
        // A diagonal move does not cut the corner of a cell that cannot be entered.
        if (!can_enter(cell, y * width_ + px) || !can_enter(cell, py * width_ + x)) {continue;}
      }
      const float step = static_cast<float>(res) * (k >= 4 ? 1.41421356F : 1.0F);
      const float g = g_[cell] + step * (1.0F + extra(next));
      if (g < g_[next]) {
        g_[next] = g;
        parent_[next] = cell;
        heap_.emplace_back(g + heuristic(px, py), next);
        std::push_heap(heap_.begin(), heap_.end(), std::greater<>());
      }
    }
  }
  if (found < 0) {
    stats.code = PlanCode::kNoPath;
    return stats;
  }

  cells_.clear();
  for (int cell = found; cell >= 0; cell = parent_[cell]) {
    cells_.push_back(cell);
  }
  std::reverse(cells_.begin(), cells_.end());
  for (const int cell : cells_) {
    stats.unknown_fraction += cost_[cell] == kUnknown ? 1.0 : 0.0;
    if (cost_[cell] != kUnknown) {
      stats.max_cell_cost = std::max(stats.max_cell_cost, static_cast<double>(cost_[cell]));
    }
  }
  stats.unknown_fraction /= static_cast<double>(cells_.size());
  stats.cost = g_[found];

  // Straighten: from each kept cell, the farthest later cell in sight at no higher cost.
  kept_.clear();
  const int count = static_cast<int>(cells_.size());
  const int look = static_cast<int>(std::ceil(6.0 / res));
  int at = 0;
  kept_.push_back(cells_[0]);
  while (at < count - 1) {
    int next = at + 1;
    for (int j = std::min(count - 1, at + look); j > at + 1; --j) {
      if (sight(cells_[at], cells_[j], g_[cells_[j]] - g_[cells_[at]] + 1.0e-4F) < kFar) {
        next = j;
        break;
      }
    }
    kept_.push_back(cells_[next]);
    at = next;
  }
  // Then drop every corner whose two segments one segment replaces at no higher cost.
  for (int pass = 0; pass < 8; ++pass) {
    bool dropped = false;
    for (size_t i = 0; i + 2 < kept_.size(); ) {
      const float two =
        sight(kept_[i], kept_[i + 1], kFar) + sight(kept_[i + 1], kept_[i + 2], kFar);
      if (sight(kept_[i], kept_[i + 2], two + 1.0e-4F) < kFar) {
        kept_.erase(kept_.begin() + static_cast<std::ptrdiff_t>(i) + 1);
        dropped = true;
      } else {
        ++i;
      }
    }
    if (!dropped) {break;}
  }

  // Points every `spacing` along the kept segments, each headed along its segment.
  const auto centre = [this, x0, y0, res](int cell, double * x, double * y) {
    *x = (x0 + cell % width_ + 0.5) * res;
    *y = (y0 + cell / width_ + 0.5) * res;
  };
  stats.min_clearance = config_.soft_radius;
  for (size_t i = 0; i + 1 < kept_.size(); ++i) {
    double ax = 0.0;
    double ay = 0.0;
    double bx = 0.0;
    double by = 0.0;
    centre(kept_[i], &ax, &ay);
    centre(kept_[i + 1], &bx, &by);
    const double length = std::hypot(bx - ax, by - ay);
    const double yaw = std::atan2(by - ay, bx - ax);
    const int pieces = std::max(1, static_cast<int>(std::ceil(length / config_.spacing)));
    for (int k = 0; k < pieces; ++k) {
      if (static_cast<int>(path_.size()) + 1 >= config_.max_points) {break;}
      const double t = static_cast<double>(k) / pieces;
      path_.push_back({ax + t * (bx - ax), ay + t * (by - ay), yaw});
    }
    stats.length += length;
  }
  double ex = 0.0;
  double ey = 0.0;
  centre(kept_.back(), &ex, &ey);
  path_.push_back({ex, ey, path_.empty() ? start.yaw : path_.back().yaw});
  for (const Point & p : path_) {
    const int cell = (index(p.y) - y0) * width_ + index(p.x) - x0;
    stats.min_clearance = std::min(stats.min_clearance, static_cast<double>(near_[cell]));
  }
  stats.code = PlanCode::kOk;
  return stats;
}

int first_blocked(
  const CostField & field, const PlannerConfig & config, const std::vector<Point> & path,
  int from, int to, double clearance)
{
  const double res = config.resolution;
  const int reach = static_cast<int>(std::ceil(clearance / res));
  to = std::min(to, static_cast<int>(path.size()));
  for (int i = std::max(from, 0); i < to; ++i) {
    const int cx = static_cast<int>(std::floor(path[i].x / res));
    const int cy = static_cast<int>(std::floor(path[i].y / res));
    for (int dy = -reach; dy <= reach; ++dy) {
      for (int dx = -reach; dx <= reach; ++dx) {
        if (field.at(cx + dx, cy + dy) != kLethal) {continue;}
        // Distance from the point to the centre of the lethal cell.
        const double ex = (cx + dx + 0.5) * res - path[i].x;
        const double ey = (cy + dy + 0.5) * res - path[i].y;
        if (ex * ex + ey * ey < clearance * clearance) {return i;}
      }
    }
  }
  return -1;
}

}  // namespace astrobot_planning
