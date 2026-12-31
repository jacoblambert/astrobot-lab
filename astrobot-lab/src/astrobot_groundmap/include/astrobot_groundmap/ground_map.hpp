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

#ifndef ASTROBOT_GROUNDMAP__GROUND_MAP_HPP_
#define ASTROBOT_GROUNDMAP__GROUND_MAP_HPP_

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cstddef>
#include <cstdint>
#include <vector>

namespace astrobot_groundmap
{

using Pose = Eigen::Isometry3d;
using Vector3 = Eigen::Vector3d;

/// What a patch keeps of the returns that fell in one cell: no points are stored.
struct Cell
{
  float mean{0.0f};      ///< weighted mean height, m, patch frame
  float weight{0.0f};    ///< sum of the returns' weights; zero: never seen
  float m2{0.0f};        ///< weighted sum of squared deviations from the mean, m^2
  int16_t low_mm{0};     ///< lowest and highest return, mm, patch frame
  int16_t high_mm{0};
};
static_assert(sizeof(Cell) == 16, "a cell is 16 bytes");

struct Config
{
  double resolution{0.10};      ///< m, cell size
  int block_cells{16};          ///< cells along a block; blocks are allocated when first hit
  int patch_blocks{16};         ///< blocks along a patch: its reach is half of that, 12.8 m
  /// A new patch is opened at a keyframe when the rover is farther than this from every patch
  /// it is writing to, m. The reach must cover `patch_spacing + max_range`.
  double patch_spacing{4.0};
  int chain{4};                 ///< patches being written to: a return goes to the nearest one
  /// A patch left behind is written to again when the rover comes back within `patch_spacing`
  /// of it no more than this far, m, after the estimate was tied to the map (start or closure).
  double reattach_distance{5.0};
  size_t max_patches{512};
  size_t max_blocks{16384};     ///< the memory ceiling: 4 KiB each at the default sizes
  double max_range{8.0};        ///< m from the sensor; farther returns are not used
  Vector3 sensor_in_base{0.4, 0.0, 0.45};
  /// Expected height error of a return: range noise seen through the ray's elevation, angle
  /// noise (sensor and attitude) seen through the range, and a floor. Returns are weighted by
  /// its inverse square.
  double range_sigma{0.01};     ///< m
  double angle_sigma{0.001};    ///< rad
  double floor_sigma{0.003};    ///< m
};

/// One cell of a composed map. `height` is NaN where nothing is known.
struct Composed
{
  float height{0.0f};   ///< m, map frame
  float spread{0.0f};   ///< m, thickness: spread of the returns about the local surface
  float weight{0.0f};
  float low{0.0f};      ///< m, map frame
  float high{0.0f};
  float step{0.0f};     ///< m, largest disagreement between the patches covering the cell
};

struct Stats
{
  size_t patches{0};
  size_t blocks{0};
  size_t bytes{0};             ///< of the cells held
  uint64_t returns_used{0};
  uint64_t returns_dropped{0};  ///< outside every patch being written to, or no memory
  uint64_t patches_opened{0};
  uint64_t patches_reattached{0};
  uint64_t patches_dropped{0};  ///< paged out at the memory ceiling, farthest first
};

/// Ground evidence accumulated from registered sweeps as elevation patches. A patch is a grid
/// in the levelled frame of the keyframe it was opened at; a correction of the keyframes moves
/// the patches and rewrites no cell. Maps are composed from the patches on request.
class GroundMap
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  explicit GroundMap(const Config & config);

  /// The odometry restarted: its frame is new, patches are no longer written to.
  void restart();

  /// One registered sweep: `count` points (x0 y0 z0 x1 ...) in the base frame at the end of the
  /// sweep. `tie_distance`: m travelled since the estimate was last tied to the map.
  void add_sweep(
    uint64_t keyframe_id, bool is_keyframe, const Pose & odom_from_base,
    const Pose & map_from_odom, const Vector3 & up_in_base, double tie_distance,
    const float * xyz, size_t count);

  /// A keyframe's corrected pose. Returns true when a patch is anchored to it and moved.
  bool correct(uint64_t keyframe_id, const Pose & map_from_base);

  /// The map over `width` x `height` cells from (origin_x, origin_y), row-major (rows along y),
  /// at the patches' resolution. In the map frame; or, given `map_from_odom`, in the odometry
  /// frame: there the patches being written to stay where the odometry put them, so the ground
  /// around the rover does not move when the map is corrected.
  void compose(
    double origin_x, double origin_y, int width, int height, Composed * out,
    const Pose * map_from_odom = nullptr) const;

  /// Map-frame bounds of everything held: false when there is nothing.
  bool bounds(double * min_x, double * min_y, double * max_x, double * max_y) const;

  const Stats & stats() const {return stats_;}
  const Config & config() const {return config_;}
  /// Changes whenever a patch moved or was written: a composed map older than this is stale.
  uint64_t revision() const {return revision_;}

private:
  struct Patch
  {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    bool used{false};
    uint64_t keyframe_id{0};
    Pose kf_from_patch{Pose::Identity()};     ///< levelling: rotation only
    Pose map_from_kf{Pose::Identity()};
    Pose map_from_patch{Pose::Identity()};
    Pose patch_from_map{Pose::Identity()};
    Pose patch_from_odom{Pose::Identity()};   ///< while it is written to
    Pose odom_from_patch{Pose::Identity()};
    Eigen::Vector2d odom_xy{Eigen::Vector2d::Zero()};
    std::vector<int32_t> blocks;              ///< patch_blocks^2 indices in the pool, -1: none
  };

  int open_patch(
    uint64_t keyframe_id, const Pose & odom_from_base, const Pose & map_from_odom,
    const Vector3 & up_in_base);
  void maintain_chain(
    uint64_t keyframe_id, bool is_keyframe, const Pose & odom_from_base,
    const Pose & map_from_odom, const Vector3 & up_in_base, double tie_distance);
  void release(int patch);
  bool drop_farthest(const Eigen::Vector2d & rover_map_xy);
  int32_t allocate_block(const Eigen::Vector2d & rover_map_xy);
  const Cell * cell(const Patch & patch, int ix, int iy) const;
  bool sample(
    const Patch & patch, double x, double y, float * height, const Cell ** nearest,
    float * slope2) const;
  /// A patch as seen from the frame a map is composed in.
  struct View
  {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    const Patch * patch{nullptr};
    Pose frame_from_patch{Pose::Identity()};
    Pose patch_from_frame{Pose::Identity()};
  };

  Config config_;
  int patch_cells_{0};
  double reach_{0.0};
  std::vector<Patch, Eigen::aligned_allocator<Patch>> patches_;
  std::vector<int> chain_;
  std::vector<std::vector<Cell>> pool_;   ///< chunks of blocks, allocated as they are needed
  std::vector<int32_t> free_blocks_;
  size_t blocks_made_{0};
  Stats stats_;
  uint64_t revision_{0};
};

}  // namespace astrobot_groundmap

#endif  // ASTROBOT_GROUNDMAP__GROUND_MAP_HPP_
