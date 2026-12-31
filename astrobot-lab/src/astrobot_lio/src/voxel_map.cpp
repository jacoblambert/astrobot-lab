// Copyright 2026 Open Space Systems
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

#include "astrobot_lio/voxel_map.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace astrobot_lio
{

namespace
{
constexpr int64_t kRange = 1 << 20;  // voxel index range per axis: +/- 2^20
}  // namespace

VoxelMap::VoxelMap(const VoxelMapConfig & config)
: config_(config)
{
  if (!(config.voxel_size > 0.0) || config.points_per_voxel < 1 ||
    config.points_per_voxel > 255 || config.capacity < 16 || !(config.keep_radius > 0.0))
  {
    throw std::invalid_argument("VoxelMap: invalid configuration");
  }
  inverse_size_ = static_cast<float>(1.0 / config.voxel_size);
  size_t slots = 32;
  while (slots < 2 * config.capacity) {slots <<= 1;}
  mask_ = slots - 1;
  keys_.assign(slots, kEmpty);
  blocks_.assign(slots, -1);
  counts_.assign(config.capacity, 0);
  storage_.assign(config.capacity * static_cast<size_t>(config.points_per_voxel) * 3, 0.0f);
  free_.resize(config.capacity);
  scratch_keys_.resize(config.capacity);
  scratch_blocks_.resize(config.capacity);
  clear();
}

void VoxelMap::clear()
{
  std::fill(keys_.begin(), keys_.end(), kEmpty);
  std::fill(counts_.begin(), counts_.end(), 0);
  for (size_t i = 0; i < config_.capacity; ++i) {
    free_[i] = static_cast<int32_t>(config_.capacity - 1 - i);
  }
  free_count_ = config_.capacity;
  used_ = 0;
  points_ = 0;
  refused_full_ = 0;
}

int64_t VoxelMap::pack(int64_t x, int64_t y, int64_t z)
{
  return ((x + kRange) << 42) | ((y + kRange) << 21) | (z + kRange);
}

int64_t VoxelMap::key(const Eigen::Vector3f & point) const
{
  const auto index = [this](float v) {
    return static_cast<int64_t>(std::floor(v * inverse_size_));
  };
  return pack(index(point.x()), index(point.y()), index(point.z()));
}

size_t VoxelMap::slot_of(int64_t key) const
{
  uint64_t h = static_cast<uint64_t>(key) * 0x9E3779B97F4A7C15ull;
  h ^= h >> 29;
  return static_cast<size_t>(h) & mask_;
}

size_t VoxelMap::find(int64_t key) const
{
  size_t slot = slot_of(key);
  while (keys_[slot] != kEmpty && keys_[slot] != key) {slot = (slot + 1) & mask_;}
  return slot;
}

bool VoxelMap::insert(const Eigen::Vector3f & point)
{
  const float limit = static_cast<float>(kRange - 2) / inverse_size_;
  if (!point.allFinite() || point.cwiseAbs().maxCoeff() >= limit) {return false;}
  const int64_t k = key(point);
  const size_t slot = find(k);
  int32_t block;
  if (keys_[slot] == kEmpty) {
    if (free_count_ == 0) {
      ++refused_full_;
      return false;
    }
    block = free_[--free_count_];
    keys_[slot] = k;
    blocks_[slot] = block;
    counts_[block] = 0;
    ++used_;
  } else {
    block = blocks_[slot];
  }
  const int count = counts_[block];
  if (count >= config_.points_per_voxel) {return false;}
  float * base = &storage_[static_cast<size_t>(block) * config_.points_per_voxel * 3];
  const float spacing2 = static_cast<float>(config_.min_spacing * config_.min_spacing);
  for (int i = 0; i < count; ++i) {
    const float dx = base[3 * i] - point.x();
    const float dy = base[3 * i + 1] - point.y();
    const float dz = base[3 * i + 2] - point.z();
    if (dx * dx + dy * dy + dz * dz < spacing2) {return false;}
  }
  base[3 * count] = point.x();
  base[3 * count + 1] = point.y();
  base[3 * count + 2] = point.z();
  counts_[block] = static_cast<uint8_t>(count + 1);
  ++points_;
  return true;
}

int VoxelMap::nearest(
  const Eigen::Vector3f & query, int k, float max_distance, Eigen::Vector3f * points,
  float * squared_distances) const
{
  if (k < 1 || !query.allFinite()) {return 0;}
  const float limit = static_cast<float>(kRange - 2) / inverse_size_;
  if (query.cwiseAbs().maxCoeff() >= limit) {return 0;}
  const float max2 = max_distance * max_distance;
  const int64_t cx = static_cast<int64_t>(std::floor(query.x() * inverse_size_));
  const int64_t cy = static_cast<int64_t>(std::floor(query.y() * inverse_size_));
  const int64_t cz = static_cast<int64_t>(std::floor(query.z() * inverse_size_));
  int found = 0;
  for (int64_t dx = -1; dx <= 1; ++dx) {
    for (int64_t dy = -1; dy <= 1; ++dy) {
      for (int64_t dz = -1; dz <= 1; ++dz) {
        const size_t slot = find(pack(cx + dx, cy + dy, cz + dz));
        if (keys_[slot] == kEmpty) {continue;}
        const int32_t block = blocks_[slot];
        const float * base = &storage_[static_cast<size_t>(block) * config_.points_per_voxel * 3];
        const int count = counts_[block];
        for (int i = 0; i < count; ++i) {
          const Eigen::Vector3f p(base[3 * i], base[3 * i + 1], base[3 * i + 2]);
          const float d2 = (p - query).squaredNorm();
          if (d2 > max2 || (found == k && d2 >= squared_distances[k - 1])) {continue;}
          // Insertion into the sorted result.
          int at = found < k ? found : k - 1;
          while (at > 0 && squared_distances[at - 1] > d2) {
            squared_distances[at] = squared_distances[at - 1];
            points[at] = points[at - 1];
            --at;
          }
          squared_distances[at] = d2;
          points[at] = p;
          if (found < k) {++found;}
        }
      }
    }
  }
  return found;
}

void VoxelMap::trim(const Eigen::Vector3f & centre)
{
  const float size = static_cast<float>(config_.voxel_size);
  const float radius2 = static_cast<float>(config_.keep_radius * config_.keep_radius);
  size_t kept = 0;
  for (size_t slot = 0; slot <= mask_; ++slot) {
    const int64_t k = keys_[slot];
    if (k == kEmpty) {continue;}
    const Eigen::Vector3f voxel_centre(
      (static_cast<float>((k >> 42) - kRange) + 0.5f) * size,
      (static_cast<float>(((k >> 21) & ((1 << 21) - 1)) - kRange) + 0.5f) * size,
      (static_cast<float>((k & ((1 << 21) - 1)) - kRange) + 0.5f) * size);
    const int32_t block = blocks_[slot];
    if ((voxel_centre - centre).squaredNorm() > radius2) {
      points_ -= counts_[block];
      counts_[block] = 0;
      free_[free_count_++] = block;
    } else {
      scratch_keys_[kept] = k;
      scratch_blocks_[kept] = block;
      ++kept;
    }
  }
  if (kept == used_) {return;}
  std::fill(keys_.begin(), keys_.end(), kEmpty);
  for (size_t i = 0; i < kept; ++i) {
    const size_t slot = find(scratch_keys_[i]);
    keys_[slot] = scratch_keys_[i];
    blocks_[slot] = scratch_blocks_[i];
  }
  used_ = kept;
}

}  // namespace astrobot_lio
