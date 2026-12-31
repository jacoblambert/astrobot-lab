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

#ifndef ASTROBOT_LIO__VOXEL_MAP_HPP_
#define ASTROBOT_LIO__VOXEL_MAP_HPP_

#include <Eigen/Core>

#include <cstddef>
#include <cstdint>
#include <vector>

namespace astrobot_lio
{

struct VoxelMapConfig
{
  double voxel_size{0.5};      ///< m
  int points_per_voxel{12};    ///< at most this many points are kept in one voxel
  /// m; a point closer than this to one already in its voxel is dropped
  double min_spacing{0.08};
  size_t capacity{1u << 16};   ///< voxels; memory is allocated once for this many
  double keep_radius{50.0};    ///< m; `trim` drops the voxels farther than this from its centre
};

/// A local point map for scan matching: a hash of voxels, each holding a few points. All memory
/// is allocated in the constructor; a full map refuses new voxels until `trim` frees some, so
/// the cost of every operation is bounded whatever the distance driven.
class VoxelMap
{
public:
  explicit VoxelMap(const VoxelMapConfig & config);

  /// Add a point. False when it is dropped: voxel full, too close to a stored point, map full,
  /// or not finite.
  bool insert(const Eigen::Vector3f & point);

  /// The up to `k` stored points nearest to `query` within `max_distance` (which must not
  /// exceed the voxel size), nearest first. Returns how many were found.
  int nearest(
    const Eigen::Vector3f & query, int k, float max_distance, Eigen::Vector3f * points,
    float * squared_distances) const;

  /// Drop every voxel whose centre is farther than `keep_radius` from `centre`.
  void trim(const Eigen::Vector3f & centre);

  void clear();

  size_t voxels() const {return used_;}
  size_t points() const {return points_;}
  size_t capacity() const {return config_.capacity;}
  /// Points refused because the map was full since the last `clear`.
  size_t refused_full() const {return refused_full_;}
  const VoxelMapConfig & config() const {return config_;}

private:
  static constexpr int64_t kEmpty = INT64_MIN;
  int64_t key(const Eigen::Vector3f & point) const;
  static int64_t pack(int64_t x, int64_t y, int64_t z);
  size_t slot_of(int64_t key) const;
  /// Slot holding `key`, or the empty slot where it would go.
  size_t find(int64_t key) const;

  VoxelMapConfig config_;
  float inverse_size_;
  size_t mask_;
  std::vector<int64_t> keys_;      ///< open-addressing table, 2 x capacity slots
  std::vector<int32_t> blocks_;    ///< point block of each slot
  std::vector<uint8_t> counts_;    ///< points stored in each block
  std::vector<float> storage_;     ///< capacity x points_per_voxel x 3
  std::vector<int32_t> free_;      ///< stack of free blocks
  std::vector<int64_t> scratch_keys_;
  std::vector<int32_t> scratch_blocks_;
  size_t free_count_{0};
  size_t used_{0};
  size_t points_{0};
  size_t refused_full_{0};
};

}  // namespace astrobot_lio

#endif  // ASTROBOT_LIO__VOXEL_MAP_HPP_
