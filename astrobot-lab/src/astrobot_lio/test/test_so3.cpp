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
// Covers: LIO-001

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include "astrobot_lio/so3.hpp"
#include "astrobot_lio/state.hpp"

using astrobot_lio::exp_so3;
using astrobot_lio::log_so3;
using astrobot_lio::Matrix3;
using astrobot_lio::Vector3;

namespace
{

const Vector3 kVectors[] = {
  Vector3(0.0, 0.0, 0.0), Vector3(1e-9, -2e-9, 3e-9), Vector3(1e-4, 2e-4, -3e-4),
  Vector3(0.3, -0.2, 0.1), Vector3(-1.2, 0.4, 2.0), Vector3(0.0, 0.0, 3.0),
  Vector3(2.2, -2.2, 0.1)};

}  // namespace

TEST(So3, ExpAndLogAreInverse)
{
  for (const auto & w : kVectors) {
    const Matrix3 r = exp_so3(w);
    EXPECT_LT((r * r.transpose() - Matrix3::Identity()).norm(), 1e-12);
    EXPECT_NEAR(r.determinant(), 1.0, 1e-12);
    EXPECT_LT((log_so3(r) - w).norm(), 1e-9) << w.transpose();
  }
}

TEST(So3, ExpMatchesAngleAxis)
{
  for (const auto & w : kVectors) {
    if (w.norm() < 1e-6) {continue;}
    const Matrix3 expected = Eigen::AngleAxisd(w.norm(), w.normalized()).toRotationMatrix();
    EXPECT_LT((exp_so3(w) - expected).norm(), 1e-12);
  }
}

TEST(So3, LogNearPiKeepsTheAxis)
{
  for (const double shortfall : {1e-3, 1e-6, 1e-9, 0.0}) {
    const Vector3 axis = Vector3(0.3, -0.5, 0.8).normalized();
    const Vector3 w = (M_PI - shortfall) * axis;
    const Vector3 back = log_so3(Eigen::AngleAxisd(w.norm(), axis).toRotationMatrix());
    // At exactly pi the axis sign is free.
    EXPECT_LT(std::min((back - w).norm(), (back + w).norm()), 1e-6) << shortfall;
  }
}

TEST(So3, RightJacobianIsTheDerivativeOfExp)
{
  const double h = 1e-6;
  for (const auto & w : kVectors) {
    Matrix3 numeric;
    for (int i = 0; i < 3; ++i) {
      Vector3 d = Vector3::Zero();
      d[i] = h;
      numeric.col(i) = (log_so3(exp_so3(w).transpose() * exp_so3(w + d)) -
        log_so3(exp_so3(w).transpose() * exp_so3(w - d))) / (2.0 * h);
    }
    EXPECT_LT((astrobot_lio::right_jacobian(w) - numeric).norm(), 1e-6) << w.transpose();
    EXPECT_LT(
      (astrobot_lio::right_jacobian(w) * astrobot_lio::right_jacobian_inverse(w) -
      Matrix3::Identity()).norm(), 1e-9) << w.transpose();
  }
}

TEST(State, PlusAndMinusAreInverse)
{
  astrobot_lio::State state;
  state.rotation = exp_so3(Vector3(0.2, -0.4, 1.1));
  state.position = Vector3(1.0, 2.0, 3.0);
  state.level = exp_so3(Vector3(0.01, -0.02, 0.0));
  astrobot_lio::ErrorVector delta;
  delta << 0.01, -0.02, 0.03, 0.1, 0.2, -0.3, 0.5, -0.4, 0.3, 1e-3, 2e-3, -3e-3, 0.01, 0.02, 0.03,
    0.02, -0.015;
  const astrobot_lio::State moved = state.plus(delta);
  EXPECT_LT((moved.minus(state) - delta).norm(), 1e-12);
  EXPECT_LT(state.plus(moved.minus(state)).minus(moved).norm(), 1e-12);
}
