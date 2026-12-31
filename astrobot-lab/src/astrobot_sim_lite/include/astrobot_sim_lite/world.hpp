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

#ifndef ASTROBOT_SIM_LITE__WORLD_HPP_
#define ASTROBOT_SIM_LITE__WORLD_HPP_

#include <Eigen/Core>
#include <optional>  // NOLINT(build/include_order): cpplint 0.11 takes it for a C header

#include <cstdint>
#include <vector>

namespace astrobot_sim_lite
{

/// One sinusoidal component of the base relief: amplitude * sin(kx * x + ky * y + phase).
struct Wave
{
  double amplitude{0.0};
  double kx{0.0};
  double ky{0.0};
  double phase{0.0};
};

/// A bowl-shaped crater with a raised rim. Its slope is continuous; the steepest part of the
/// wall, halfway to the rim, is 1.5 * (depth + rim_height) / radius.
struct Crater
{
  double x{0.0};
  double y{0.0};
  double radius{5.0};      ///< rim radius, m
  double depth{1.0};       ///< floor below the surrounding ground, m
  double rim_height{0.2};  ///< rim above the surrounding ground, m
};

/// A rock: an ellipsoid sitting on the ground, partly buried.
struct Rock
{
  double x{0.0};
  double y{0.0};
  double radius_xy{0.2};  ///< horizontal semi-axis, m
  double height{0.2};     ///< top above local ground, m
  uint32_t id{0};
};

/// An axis-aligned box standing on the ground (a structure of known geometry).
struct Box
{
  double x{0.0};
  double y{0.0};
  double half_x{0.5};
  double half_y{0.5};
  double height{1.0};
  uint32_t id{0};
};

struct WorldConfig
{
  double size_x{60.0};      ///< extent, m; the world spans [0, size_x] x [0, size_y]
  double size_y{60.0};
  double resolution{0.05};  ///< height grid cell, m
  double slope_x{0.0};      ///< constant ground slope dz/dx
  double slope_y{0.0};
  std::vector<Wave> waves;
  std::vector<Crater> craters;
  std::vector<Rock> rocks;
  std::vector<Box> boxes;
};

/// Rock field drawn from a seed: `count` rocks, uniform in the world, clear of `keep_out`
/// circles (x, y, radius).
struct RockFieldConfig
{
  uint64_t seed{1};
  int count{100};
  double min_height{0.10};
  double max_height{0.50};
  double min_spacing{1.0};
  std::vector<Eigen::Vector3d> keep_out;
};
std::vector<Rock> make_rock_field(const WorldConfig & world, const RockFieldConfig & config);

struct RayHit
{
  double range{0.0};
  Eigen::Vector3d point{Eigen::Vector3d::Zero()};
};

/// A static world: smooth analytic ground (waves, slope, craters) with rocks and boxes on it,
/// sampled into a height grid for ray casting. The analytic ground stays available: the rover
/// rides on it, so its pose is smooth.
class World
{
public:
  explicit World(const WorldConfig & config);

  const WorldConfig & config() const {return config_;}

  /// Height of the smooth ground (no rocks, no boxes), valid anywhere.
  double ground(double x, double y) const;
  /// Gradient (dz/dx, dz/dy) of the smooth ground.
  Eigen::Vector2d ground_gradient(double x, double y) const;
  /// Height of the surface including rocks and boxes, bilinear on the grid. Outside the world
  /// the smooth ground is returned.
  double surface(double x, double y) const;
  bool inside(double x, double y) const;

  /// First intersection of the ray origin + s * direction (unit vector) with the surface, for
  /// min_range <= s <= max_range. No hit when the ray leaves the world first.
  std::optional<RayHit> cast(
    const Eigen::Vector3d & origin, const Eigen::Vector3d & direction,
    double min_range, double max_range) const;

  int cells_x() const {return nx_;}
  int cells_y() const {return ny_;}

private:
  double node(int ix, int iy) const {return grid_[static_cast<size_t>(iy) * nx_ + ix];}
  double below(const Eigen::Vector3d & p) const {return p.z() - surface(p.x(), p.y());}

  WorldConfig config_;
  int nx_{0};
  int ny_{0};
  std::vector<float> grid_;     ///< heights at nodes (ix * resolution, iy * resolution)
  int block_{32};               ///< cells per coarse block
  int bx_{0};
  int by_{0};
  std::vector<float> block_max_;  ///< highest node of each coarse block (with a one-node skirt)
};

}  // namespace astrobot_sim_lite

#endif  // ASTROBOT_SIM_LITE__WORLD_HPP_
