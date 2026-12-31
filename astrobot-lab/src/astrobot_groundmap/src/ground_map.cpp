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

#include "astrobot_groundmap/ground_map.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace astrobot_groundmap
{

namespace
{

constexpr size_t kChunkBlocks = 256;   ///< blocks allocated together
constexpr double kRefineTilt = 0.01;   ///< rad; a patch tilted more is sampled twice

/// base <- patch: z along up, x along the base's x made horizontal. Rotation only.
Pose levelled(const Vector3 & up_in_base)
{
  const Vector3 z = up_in_base.normalized();
  Vector3 x = Vector3::UnitX() - z * z.x();
  if (x.norm() < 1e-6) {
    x = Vector3::UnitY() - z * z.y();
  }
  x.normalize();
  Pose out = Pose::Identity();
  out.linear().col(0) = x;
  out.linear().col(1) = z.cross(x);
  out.linear().col(2) = z;
  return out;
}

int16_t to_mm(double metres)
{
  return static_cast<int16_t>(std::clamp(std::lround(metres * 1e3), -32767L, 32767L));
}

}  // namespace

GroundMap::GroundMap(const Config & config)
: config_(config)
{
  if (!(config_.resolution > 0.0) || config_.block_cells < 4 || config_.block_cells > 64 ||
    config_.patch_blocks < 2 || config_.patch_blocks > 64 || config_.chain < 1 ||
    config_.max_patches < static_cast<size_t>(config_.chain) + 1 || config_.max_blocks < 1 ||
    !(config_.max_range > 0.0) || !(config_.patch_spacing > 0.0) ||
    !(config_.floor_sigma > 0.0) || config_.range_sigma < 0.0 || config_.angle_sigma < 0.0)
  {
    throw std::invalid_argument("ground map: invalid configuration");
  }
  patch_cells_ = config_.patch_blocks * config_.block_cells;
  reach_ = 0.5 * patch_cells_ * config_.resolution;
  if (reach_ < config_.patch_spacing + config_.max_range) {
    throw std::invalid_argument("ground map: a patch must reach patch_spacing + max_range");
  }
  if (reach_ > 30.0) {
    throw std::invalid_argument("ground map: patch heights are held within 32 m");
  }
  patches_.resize(config_.max_patches);
  const size_t table = static_cast<size_t>(config_.patch_blocks) * config_.patch_blocks;
  for (Patch & patch : patches_) {
    patch.blocks.assign(table, -1);
  }
  chain_.reserve(static_cast<size_t>(config_.chain) + 1);
  pool_.reserve(config_.max_blocks / kChunkBlocks + 1);
  free_blocks_.reserve(config_.max_blocks);
}

void GroundMap::restart()
{
  chain_.clear();
}

void GroundMap::release(int index)
{
  Patch & patch = patches_[index];
  for (int32_t & block : patch.blocks) {
    if (block >= 0) {
      free_blocks_.push_back(block);
      block = -1;
    }
  }
  patch.used = false;
  chain_.erase(std::remove(chain_.begin(), chain_.end(), index), chain_.end());
  --stats_.patches;
  ++revision_;
}

bool GroundMap::drop_farthest(const Eigen::Vector2d & rover_map_xy)
{
  // Patches no longer written to go first; under a very small ceiling, those still written to,
  // except the one nearest to the rover.
  int farthest = -1, nearest = -1;
  double distance = -1.0, least = std::numeric_limits<double>::max();
  for (int pass = 0; pass < 2 && farthest < 0; ++pass) {
    for (size_t i = 0; i < patches_.size(); ++i) {
      const Patch & patch = patches_[i];
      const bool written =
        std::find(chain_.begin(), chain_.end(), static_cast<int>(i)) != chain_.end();
      if (!patch.used || written != (pass == 1)) {
        continue;
      }
      const double d = (patch.map_from_patch.translation().head<2>() - rover_map_xy).norm();
      if (d > distance) {
        distance = d;
        farthest = static_cast<int>(i);
      }
      if (d < least) {
        least = d;
        nearest = static_cast<int>(i);
      }
    }
    if (pass == 1 && farthest == nearest) {
      farthest = -1;
    }
  }
  if (farthest < 0) {
    return false;
  }
  release(farthest);
  ++stats_.patches_dropped;
  return true;
}

int32_t GroundMap::allocate_block(const Eigen::Vector2d & rover_map_xy)
{
  const size_t cells = static_cast<size_t>(config_.block_cells) * config_.block_cells;
  if (free_blocks_.empty() && blocks_made_ >= config_.max_blocks) {
    drop_farthest(rover_map_xy);
  }
  if (!free_blocks_.empty()) {
    const int32_t block = free_blocks_.back();
    free_blocks_.pop_back();
    Cell * first = &pool_[block / kChunkBlocks][(block % kChunkBlocks) * cells];
    std::fill(first, first + cells, Cell{});
    return block;
  }
  if (blocks_made_ >= config_.max_blocks) {
    return -1;
  }
  if (blocks_made_ % kChunkBlocks == 0) {
    pool_.emplace_back(kChunkBlocks * cells);
  }
  return static_cast<int32_t>(blocks_made_++);
}

int GroundMap::open_patch(
  uint64_t keyframe_id, const Pose & odom_from_base, const Pose & map_from_odom,
  const Vector3 & up_in_base)
{
  const Eigen::Vector2d rover = (map_from_odom * odom_from_base).translation().head<2>();
  int slot = -1;
  for (int pass = 0; pass < 2 && slot < 0; ++pass) {
    for (size_t i = 0; i < patches_.size(); ++i) {
      if (!patches_[i].used) {
        slot = static_cast<int>(i);
        break;
      }
    }
    if (slot < 0 && !drop_farthest(rover)) {
      return -1;
    }
  }
  if (slot < 0) {
    return -1;
  }
  Patch & patch = patches_[slot];
  patch.used = true;
  patch.keyframe_id = keyframe_id;
  patch.kf_from_patch = levelled(up_in_base);
  patch.map_from_kf = map_from_odom * odom_from_base;
  patch.map_from_patch = patch.map_from_kf * patch.kf_from_patch;
  patch.patch_from_map = patch.map_from_patch.inverse();
  const Pose odom_from_patch = odom_from_base * patch.kf_from_patch;
  patch.odom_from_patch = odom_from_patch;
  patch.patch_from_odom = odom_from_patch.inverse();
  patch.odom_xy = odom_from_patch.translation().head<2>();
  ++stats_.patches;
  ++stats_.patches_opened;
  ++revision_;
  return slot;
}

void GroundMap::maintain_chain(
  uint64_t keyframe_id, bool is_keyframe, const Pose & odom_from_base,
  const Pose & map_from_odom, const Vector3 & up_in_base, double tie_distance)
{
  const Eigen::Vector2d rover = odom_from_base.translation().head<2>();
  for (const int index : chain_) {
    if ((patches_[index].odom_xy - rover).norm() <= config_.patch_spacing) {
      return;
    }
  }
  int next = -1;
  if (tie_distance <= config_.reattach_distance) {
    // The estimate is tied to the map: a patch left here earlier can be written to again.
    const Eigen::Vector2d rover_map = (map_from_odom * odom_from_base).translation().head<2>();
    double nearest = config_.patch_spacing;
    for (size_t i = 0; i < patches_.size(); ++i) {
      const Patch & patch = patches_[i];
      if (!patch.used ||
        std::find(chain_.begin(), chain_.end(), static_cast<int>(i)) != chain_.end())
      {
        continue;
      }
      const double d = (patch.map_from_patch.translation().head<2>() - rover_map).norm();
      if (d <= nearest) {
        nearest = d;
        next = static_cast<int>(i);
      }
    }
    if (next >= 0) {
      Patch & patch = patches_[next];
      patch.patch_from_odom = patch.patch_from_map * map_from_odom;
      patch.odom_from_patch = patch.patch_from_odom.inverse();
      patch.odom_xy = patch.odom_from_patch.translation().head<2>();
      ++stats_.patches_reattached;
    }
  }
  if (next < 0 && is_keyframe) {
    next = open_patch(keyframe_id, odom_from_base, map_from_odom, up_in_base);
  }
  if (next < 0) {
    return;
  }
  if (chain_.size() >= static_cast<size_t>(config_.chain)) {
    // Stop writing to the patch farthest from the rover.
    auto farthest = std::max_element(
      chain_.begin(), chain_.end(), [&](int a, int b) {
        return (patches_[a].odom_xy - rover).squaredNorm() <
               (patches_[b].odom_xy - rover).squaredNorm();
      });
    chain_.erase(farthest);
  }
  chain_.push_back(next);
}

void GroundMap::add_sweep(
  uint64_t keyframe_id, bool is_keyframe, const Pose & odom_from_base,
  const Pose & map_from_odom, const Vector3 & up_in_base, double tie_distance,
  const float * xyz, size_t count)
{
  maintain_chain(
    keyframe_id, is_keyframe, odom_from_base, map_from_odom, up_in_base,
    tie_distance);
  if (chain_.empty() || xyz == nullptr) {
    stats_.returns_dropped += count;
    return;
  }
  const Eigen::Vector2d rover_map = (map_from_odom * odom_from_base).translation().head<2>();
  const Vector3 up = up_in_base.normalized();
  const double max_range2 = config_.max_range * config_.max_range;
  const double floor2 = config_.floor_sigma * config_.floor_sigma;
  const double inverse_resolution = 1.0 / config_.resolution;
  const int block_cells = config_.block_cells;
  uint64_t used = 0;
  for (size_t i = 0; i < count; ++i) {
    const Vector3 p(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]);
    const Vector3 ray = p - config_.sensor_in_base;
    const double range2 = ray.squaredNorm();
    if (!(range2 <= max_range2) || range2 < 1e-6) {
      continue;
    }
    const Vector3 q = odom_from_base * p;
    int best = chain_.front();
    double best_d2 = std::numeric_limits<double>::max();
    for (const int index : chain_) {
      const double d2 = (patches_[index].odom_xy - q.head<2>()).squaredNorm();
      if (d2 < best_d2) {
        best_d2 = d2;
        best = index;
      }
    }
    Patch & patch = patches_[best];
    const Vector3 local = patch.patch_from_odom * q;
    const int ix = static_cast<int>(std::floor((local.x() + reach_) * inverse_resolution));
    const int iy = static_cast<int>(std::floor((local.y() + reach_) * inverse_resolution));
    if (ix < 0 || iy < 0 || ix >= patch_cells_ || iy >= patch_cells_) {
      continue;
    }
    int32_t & block = patch.blocks[(iy / block_cells) * config_.patch_blocks + ix / block_cells];
    if (block < 0) {
      block = allocate_block(rover_map);
      if (block < 0) {
        continue;
      }
    }
    Cell & cell = pool_[block / kChunkBlocks][
      (block % kChunkBlocks) * block_cells * block_cells +
      (iy % block_cells) * block_cells + ix % block_cells];
    // Expected height error of this return, as a weight relative to the floor.
    const double sine = ray.dot(up);   // times the range
    const double variance = config_.range_sigma * config_.range_sigma * sine * sine / range2 +
      config_.angle_sigma * config_.angle_sigma * range2 + floor2;
    const float weight = static_cast<float>(floor2 / variance);
    const float height = static_cast<float>(local.z());
    const int16_t mm = to_mm(local.z());
    if (cell.weight <= 0.0f) {
      cell.mean = height;
      cell.weight = weight;
      cell.m2 = 0.0f;
      cell.low_mm = mm;
      cell.high_mm = mm;
    } else {
      const float total = cell.weight + weight;
      const float delta = height - cell.mean;
      cell.mean += delta * weight / total;
      cell.m2 += weight * delta * (height - cell.mean);
      cell.weight = total;
      cell.low_mm = std::min(cell.low_mm, mm);
      cell.high_mm = std::max(cell.high_mm, mm);
    }
    ++used;
  }
  stats_.returns_used += used;
  stats_.returns_dropped += count - used;
  stats_.blocks = blocks_made_ - free_blocks_.size();
  stats_.bytes = stats_.blocks * static_cast<size_t>(block_cells) * block_cells * sizeof(Cell);
  if (used > 0) {
    ++revision_;
  }
}

bool GroundMap::correct(uint64_t keyframe_id, const Pose & map_from_base)
{
  for (Patch & patch : patches_) {
    if (patch.used && patch.keyframe_id == keyframe_id) {
      patch.map_from_kf = map_from_base;
      patch.map_from_patch = patch.map_from_kf * patch.kf_from_patch;
      patch.patch_from_map = patch.map_from_patch.inverse();
      ++revision_;
      return true;
    }
  }
  return false;
}

const Cell * GroundMap::cell(const Patch & patch, int ix, int iy) const
{
  if (ix < 0 || iy < 0 || ix >= patch_cells_ || iy >= patch_cells_) {
    return nullptr;
  }
  const int block_cells = config_.block_cells;
  const int32_t block =
    patch.blocks[(iy / block_cells) * config_.patch_blocks + ix / block_cells];
  if (block < 0) {
    return nullptr;
  }
  const Cell * out = &pool_[block / kChunkBlocks][
    (block % kChunkBlocks) * block_cells * block_cells +
    (iy % block_cells) * block_cells + ix % block_cells];
  return out->weight > 0.0f ? out : nullptr;
}

bool GroundMap::sample(
  const Patch & patch, double x, double y, float * height, const Cell ** nearest,
  float * slope2) const
{
  const double gx = (x + reach_) / config_.resolution - 0.5;
  const double gy = (y + reach_) / config_.resolution - 0.5;
  const int ix = static_cast<int>(std::floor(gx));
  const int iy = static_cast<int>(std::floor(gy));
  const double fx = gx - ix, fy = gy - iy;
  const Cell * c00 = cell(patch, ix, iy);
  const Cell * c10 = cell(patch, ix + 1, iy);
  const Cell * c01 = cell(patch, ix, iy + 1);
  const Cell * c11 = cell(patch, ix + 1, iy + 1);
  *nearest = fy < 0.5 ? (fx < 0.5 ? c00 : c10) : (fx < 0.5 ? c01 : c11);
  if (*nearest == nullptr) {
    return false;
  }
  // Between the centres of the cells that were seen.
  double sum = 0.0, total = 0.0;
  const Cell * cells[4] = {c00, c10, c01, c11};
  const double weights[4] = {(1 - fx) * (1 - fy), fx * (1 - fy), (1 - fx) * fy, fx * fy};
  for (int k = 0; k < 4; ++k) {
    if (cells[k] != nullptr) {
      sum += weights[k] * cells[k]->mean;
      total += weights[k];
    }
  }
  *height = static_cast<float>(sum / total);
  if (c00 != nullptr && c10 != nullptr && c01 != nullptr && c11 != nullptr) {
    const double sx = 0.5 * ((c10->mean + c11->mean) - (c00->mean + c01->mean)) /
      config_.resolution;
    const double sy = 0.5 * ((c01->mean + c11->mean) - (c00->mean + c10->mean)) /
      config_.resolution;
    *slope2 = static_cast<float>(sx * sx + sy * sy);
  } else {
    *slope2 = -1.0f;
  }
  return true;
}

void GroundMap::compose(
  double origin_x, double origin_y, int width, int height, Composed * out,
  const Pose * map_from_odom) const
{
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const double resolution = config_.resolution;
  const double cover = reach_ * std::sqrt(2.0);
  const double max_x = origin_x + width * resolution, max_y = origin_y + height * resolution;
  std::vector<View, Eigen::aligned_allocator<View>> candidates;
  const Pose odom_from_map =
    map_from_odom != nullptr ? map_from_odom->inverse() : Pose::Identity();
  for (size_t i = 0; i < patches_.size(); ++i) {
    const Patch & patch = patches_[i];
    if (!patch.used) {
      continue;
    }
    View view;
    view.patch = &patch;
    if (map_from_odom == nullptr) {
      view.frame_from_patch = patch.map_from_patch;
      view.patch_from_frame = patch.patch_from_map;
    } else if (std::find(chain_.begin(), chain_.end(), static_cast<int>(i)) != chain_.end()) {
      view.frame_from_patch = patch.odom_from_patch;
      view.patch_from_frame = patch.patch_from_odom;
    } else {
      view.frame_from_patch = odom_from_map * patch.map_from_patch;
      view.patch_from_frame = view.frame_from_patch.inverse();
    }
    const Vector3 & at = view.frame_from_patch.translation();
    if (at.x() + cover < origin_x || at.x() - cover > max_x || at.y() + cover < origin_y ||
      at.y() - cover > max_y)
    {
      continue;
    }
    candidates.push_back(view);
  }
  for (int row = 0; row < height; ++row) {
    for (int column = 0; column < width; ++column) {
      Composed & cell = out[static_cast<size_t>(row) * width + column];
      cell = Composed{nan, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
      const double x = origin_x + (column + 0.5) * resolution;
      const double y = origin_y + (row + 0.5) * resolution;
      double weight = 0.0, sum_z = 0.0, sum_z2 = 0.0, sum_var = 0.0;
      double lowest = 0.0, highest = 0.0, low = 0.0, high = 0.0;
      for (const View & view : candidates) {
        const Patch * patch = view.patch;
        const Vector3 & at = view.frame_from_patch.translation();
        Vector3 local = view.patch_from_frame * Vector3(x, y, at.z());
        if (std::abs(local.x()) >= reach_ || std::abs(local.y()) >= reach_) {
          continue;
        }
        float h = 0.0f, slope2 = 0.0f;
        const Cell * nearest = nullptr;
        if (!sample(*patch, local.x(), local.y(), &h, &nearest, &slope2)) {
          continue;
        }
        Vector3 world = view.frame_from_patch * Vector3(local.x(), local.y(), h);
        if (1.0 - view.frame_from_patch.linear()(2, 2) > 0.5 * kRefineTilt * kRefineTilt) {
          // A tilted patch: the column through (x, y) meets its surface a little aside.
          local = view.patch_from_frame * Vector3(x, y, world.z());
          const Cell * again = nullptr;
          float h2 = 0.0f, s2 = 0.0f;
          if (sample(*patch, local.x(), local.y(), &h2, &again, &s2)) {
            h = h2;
            slope2 = s2;
            nearest = again;
            world = view.frame_from_patch * Vector3(local.x(), local.y(), h);
          }
        }
        const double z = world.z();
        double variance = nearest->m2 / nearest->weight;
        if (slope2 >= 0.0f) {
          // A slope spreads the heights inside a cell by itself: not thickness.
          variance -= slope2 * resolution * resolution / 12.0;
        }
        variance = std::max(0.0, variance);
        const double cell_low = z + 1e-3 * nearest->low_mm - nearest->mean;
        const double cell_high = z + 1e-3 * nearest->high_mm - nearest->mean;
        if (weight <= 0.0) {
          lowest = highest = z;
          low = cell_low;
          high = cell_high;
        } else {
          lowest = std::min(lowest, z);
          highest = std::max(highest, z);
          low = std::min(low, cell_low);
          high = std::max(high, cell_high);
        }
        weight += nearest->weight;
        sum_z += nearest->weight * z;
        sum_z2 += nearest->weight * z * z;
        sum_var += nearest->weight * variance;
      }
      if (weight <= 0.0) {
        continue;
      }
      const double mean = sum_z / weight;
      const double between = std::max(0.0, sum_z2 / weight - mean * mean);
      cell.height = static_cast<float>(mean);
      cell.spread = static_cast<float>(std::sqrt(sum_var / weight + between));
      cell.weight = static_cast<float>(weight);
      cell.low = static_cast<float>(low);
      cell.high = static_cast<float>(high);
      cell.step = static_cast<float>(highest - lowest);
    }
  }
}

bool GroundMap::bounds(double * min_x, double * min_y, double * max_x, double * max_y) const
{
  bool any = false;
  const double cover = reach_ * std::sqrt(2.0);
  for (const Patch & patch : patches_) {
    if (!patch.used) {
      continue;
    }
    const Vector3 & at = patch.map_from_patch.translation();
    if (!any) {
      *min_x = at.x() - cover;
      *max_x = at.x() + cover;
      *min_y = at.y() - cover;
      *max_y = at.y() + cover;
      any = true;
    } else {
      *min_x = std::min(*min_x, at.x() - cover);
      *max_x = std::max(*max_x, at.x() + cover);
      *min_y = std::min(*min_y, at.y() - cover);
      *max_y = std::max(*max_y, at.y() + cover);
    }
  }
  return any;
}

}  // namespace astrobot_groundmap
