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

#include "astrobot_lio/registration.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>

namespace astrobot_lio
{

namespace
{

VoxelMapConfig map_config(const RegistrationConfig & config)
{
  VoxelMapConfig map;
  map.voxel_size = config.voxel_size;
  map.points_per_voxel = config.points_per_voxel;
  map.min_spacing = config.min_spacing;
  map.capacity = config.capacity;
  map.keep_radius = 1e6;
  return map;
}

constexpr int kNeighbours = 5;

}  // namespace

Registration::Registration(const RegistrationConfig & config)
: config_(config), target_(map_config(config))
{
}

void Registration::set_target(const float * xyz, size_t count)
{
  target_.clear();
  for (size_t i = 0; i < count; ++i) {
    target_.insert(Eigen::Vector3f(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]));
  }
}

RegistrationResult Registration::align(
  const float * source, size_t count, const Pose & initial) const
{
  RegistrationResult result;
  result.target_from_source = initial;
  if (source == nullptr || count == 0 || target_.points() == 0) {return result;}
  const size_t stride = std::max<size_t>(
    1, (count + static_cast<size_t>(config_.max_source_points) - 1) /
    static_cast<size_t>(std::max(1, config_.max_source_points)));
  const size_t used = (count + stride - 1) / stride;
  result.source_points = static_cast<int>(used);

  Matrix3 rotation = initial.linear();
  Vector3 translation = initial.translation();
  const double thickness2 = config_.max_plane_thickness * config_.max_plane_thickness;
  const double extent2 = config_.min_plane_extent * config_.min_plane_extent;
  const int stages = std::max(1, config_.stages);
  const double shrink = stages > 1 ?
    std::pow(config_.last_distance / config_.first_distance, 1.0 / (stages - 1)) : 1.0;
  double distance = std::min(config_.first_distance, config_.voxel_size);
  Matrix6 hth = Matrix6::Zero();
  for (int stage = 0; stage < stages; ++stage, distance *= shrink) {
    const float reach = static_cast<float>(std::min(config_.voxel_size, 2.0 * distance));
    for (int iteration = 0; iteration < config_.iterations_per_stage; ++iteration) {
      hth.setZero();
      Vector6 htz = Vector6::Zero();
      double sum2 = 0.0, surface2 = 0.0;
      int matched = 0, off_surface = 0;
      const Matrix3 rotation_inverse = rotation.transpose();
      for (size_t i = 0; i < count; i += stride) {
        const Vector3 p(source[3 * i], source[3 * i + 1], source[3 * i + 2]);
        const Vector3 w = rotation * p + translation;
        Eigen::Vector3f neighbours[kNeighbours];
        float distances[kNeighbours];
        if (target_.nearest(w.cast<float>(), kNeighbours, reach, neighbours, distances) <
          kNeighbours)
        {
          continue;
        }
        Vector3 centroid = Vector3::Zero();
        for (const auto & n : neighbours) {
          centroid += n.cast<double>();
        }
        centroid /= kNeighbours;
        Matrix3 scatter = Matrix3::Zero();
        for (const auto & n : neighbours) {
          const Vector3 d = n.cast<double>() - centroid;
          scatter += d * d.transpose();
        }
        scatter /= kNeighbours;
        Eigen::SelfAdjointEigenSolver<Matrix3> eigen;
        eigen.computeDirect(scatter);
        if (eigen.eigenvalues()[0] > thickness2 || eigen.eigenvalues()[1] < extent2) {continue;}
        const Vector3 normal = eigen.eigenvectors().col(0);
        const double residual = normal.dot(w - centroid);
        if (std::abs(residual) > distance) {
          ++off_surface;
          continue;
        }
        Vector6 j;
        j.head<3>() = p.cross(rotation_inverse * normal);
        j.tail<3>() = rotation_inverse * normal;   // translation step in the source frame
        hth.noalias() += j * j.transpose();
        htz.noalias() += j * residual;
        sum2 += residual * residual;
        surface2 += std::max(0.0, eigen.eigenvalues()[0]);
        ++matched;
      }
      result.matched = matched;
      result.rms = matched > 0 ? std::sqrt(sum2 / matched) : 0.0;
      result.surface_rms = matched > 0 ? std::sqrt(surface2 / matched) : 0.0;
      result.outlier_ratio = matched + off_surface > 0 ?
        static_cast<double>(off_surface) / (matched + off_surface) : 0.0;
      if (matched < config_.min_matches) {
        result.converged = false;
        result.target_from_source.linear() = rotation;
        result.target_from_source.translation() = translation;
        result.inlier_ratio = static_cast<double>(matched) / static_cast<double>(used);
        return result;
      }
      // A little damping keeps unconstrained directions (bare ground) where they are.
      Matrix6 damped = hth;
      damped.diagonal().array() += 1e-3 * matched;
      const Vector6 step = damped.ldlt().solve(-htz);
      translation += rotation * step.tail<3>();
      rotation = normalized(rotation * exp_so3(step.head<3>()));
      if (step.head<3>().norm() < 1e-5 && step.tail<3>().norm() < 1e-4) {break;}
    }
  }
  result.converged = true;
  result.target_from_source.linear() = rotation;
  result.target_from_source.translation() = translation;
  result.inlier_ratio = static_cast<double>(result.matched) / static_cast<double>(used);
  result.information = hth;
  Eigen::SelfAdjointEigenSolver<Matrix3> rotation_part, translation_part;
  rotation_part.computeDirect(hth.block<3, 3>(0, 0));
  translation_part.computeDirect(hth.block<3, 3>(3, 3));
  result.observability.head<3>() = translation_part.eigenvalues() / result.matched;
  result.observability.tail<3>() = rotation_part.eigenvalues() / result.matched;
  return result;
}

}  // namespace astrobot_lio
