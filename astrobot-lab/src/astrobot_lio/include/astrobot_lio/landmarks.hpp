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

#ifndef ASTROBOT_LIO__LANDMARKS_HPP_
#define ASTROBOT_LIO__LANDMARKS_HPP_

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cstddef>
#include <cstdint>
#include <vector>

#include "astrobot_lio/pose_graph.hpp"

namespace astrobot_lio
{

/// A rock seen in a cloud: where it stands and how big it looks.
struct Rock
{
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  Vector3 position{Vector3::Zero()};  ///< centre of its points, on the ground, cloud frame
  double height{0.0};                 ///< top above the local ground, m
  double radius{0.0};                 ///< half its horizontal extent, m
  int points{0};
};

using Rocks = std::vector<Rock, Eigen::aligned_allocator<Rock>>;

struct RockConfig
{
  double ground_cell{0.4};      ///< m; the ground is the median of the lowest points around
  double cluster_cell{0.2};     ///< m; rock points in touching cells are one rock
  double min_height{0.10};      ///< m above the local ground to count as a rock point
  int min_points{4};
  double max_radius{1.0};       ///< m; larger clusters are terrain, not a rock
  double max_range{12.0};       ///< m from the cloud's origin
};

/// The rocks standing out of a cloud (x0 y0 z0 ...). `up` is the up direction in the cloud's
/// frame; the cloud should be dense enough to show the ground around each rock.
Rocks extract_rocks(
  const float * xyz, size_t count, const Vector3 & up, const RockConfig & config = RockConfig());

struct ConstellationConfig
{
  double tolerance{0.35};       ///< m; two rocks match when they land this close
  double pair_tolerance{0.25};  ///< m; a pair of rocks matches a pair with this spacing error
  double min_pair_length{1.5};  ///< m; shorter pairs fix the heading too loosely
  int min_inliers{6};
  double min_inlier_ratio{0.4};  ///< of the smaller set's rocks that fall inside the other's area
  double max_height_ratio{2.5};  ///< a rock does not match one this many times taller or shorter
};

struct ConstellationMatch
{
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  bool found{false};
  Pose target_from_source{Pose::Identity()};  ///< x, y and heading; z, roll, pitch from `guess`
  int inliers{0};
  int candidates{0};   ///< source rocks that could have matched
};

/// Find the planar motion (x, y, heading about `up`) that lays the source rocks on the target
/// rocks, by trying every pair of rocks against every pair with the same spacing. Both sets
/// are in frames whose z is close to up. Height, roll and pitch are taken from `guess`
/// (target <- source), and only motions within `max_shift` and `max_turn` of it are
/// considered.
ConstellationMatch match_constellations(
  const Rocks & source, const Rocks & target, const Pose & guess, double max_shift,
  double max_turn, const ConstellationConfig & config = ConstellationConfig());

}  // namespace astrobot_lio

#endif  // ASTROBOT_LIO__LANDMARKS_HPP_
