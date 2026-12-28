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
#ifndef ASTROBOT_LIO__SO3_HPP_
#define ASTROBOT_LIO__SO3_HPP_

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>

namespace astrobot_lio
{

using Matrix3 = Eigen::Matrix3d;
using Vector3 = Eigen::Vector3d;

/// Skew-symmetric matrix: hat(a) * b = a x b.
inline Matrix3 hat(const Vector3 & v)
{
  Matrix3 m;
  m << 0.0, -v.z(), v.y(),
    v.z(), 0.0, -v.x(),
    -v.y(), v.x(), 0.0;
  return m;
}

/// Rotation matrix of a rotation vector (Rodrigues), exact to first order near zero.
inline Matrix3 exp_so3(const Vector3 & w)
{
  const double angle2 = w.squaredNorm();
  const Matrix3 k = hat(w);
  if (angle2 < 1e-16) {
    return Matrix3::Identity() + k + 0.5 * k * k;
  }
  const double angle = std::sqrt(angle2);
  return Matrix3::Identity() + (std::sin(angle) / angle) * k +
         ((1.0 - std::cos(angle)) / angle2) * k * k;
}

/// Rotation vector of a rotation matrix, angle in [0, pi].
inline Vector3 log_so3(const Matrix3 & r)
{
  const double cosine = std::min(1.0, std::max(-1.0, 0.5 * (r.trace() - 1.0)));
  const Vector3 axis2(r(2, 1) - r(1, 2), r(0, 2) - r(2, 0), r(1, 0) - r(0, 1));
  const double angle = std::acos(cosine);
  if (angle < 1e-7) {
    return 0.5 * axis2;
  }
  if (angle > 3.141592653589793 - 1e-5) {
    // Near pi the antisymmetric part vanishes: take the axis from the symmetric part.
    // The symmetric part alone: the antisymmetric one would add a first-order error.
    const Matrix3 s = 0.25 * (r + r.transpose()) + 0.5 * Matrix3::Identity();
    int i = 0;
    s.diagonal().maxCoeff(&i);
    Vector3 axis = s.col(i) / std::sqrt(std::max(s(i, i), 1e-12));
    if (axis.dot(axis2) < 0.0) {axis = -axis;}
    return angle * axis.normalized();
  }
  return (angle / (2.0 * std::sin(angle))) * axis2;
}

/// Right Jacobian of SO(3): exp(w + dw) ~= exp(w) * exp(Jr(w) * dw).
inline Matrix3 right_jacobian(const Vector3 & w)
{
  const double angle2 = w.squaredNorm();
  const Matrix3 k = hat(w);
  if (angle2 < 1e-10) {
    return Matrix3::Identity() - 0.5 * k + (1.0 / 6.0) * k * k;
  }
  const double angle = std::sqrt(angle2);
  return Matrix3::Identity() - ((1.0 - std::cos(angle)) / angle2) * k +
         ((angle - std::sin(angle)) / (angle2 * angle)) * k * k;
}

/// Inverse of the right Jacobian.
inline Matrix3 right_jacobian_inverse(const Vector3 & w)
{
  const double angle2 = w.squaredNorm();
  const Matrix3 k = hat(w);
  if (angle2 < 1e-10) {
    return Matrix3::Identity() + 0.5 * k + (1.0 / 12.0) * k * k;
  }
  const double angle = std::sqrt(angle2);
  const double c = 1.0 / angle2 - (1.0 + std::cos(angle)) / (2.0 * angle * std::sin(angle));
  return Matrix3::Identity() + 0.5 * k + c * k * k;
}

/// Re-orthonormalise a rotation matrix that drifted through repeated products.
inline Matrix3 normalized(const Matrix3 & r)
{
  return Eigen::Quaterniond(r).normalized().toRotationMatrix();
}

}  // namespace astrobot_lio

#endif  // ASTROBOT_LIO__SO3_HPP_
