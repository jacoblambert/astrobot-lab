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

// Covers: LIO-030, LIO-031, LIO-032

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

#include "astrobot_lio/pose_graph.hpp"

using astrobot_lio::Matrix3;
using astrobot_lio::Matrix6;
using astrobot_lio::Pose;
using astrobot_lio::PoseGraph;
using astrobot_lio::Vector3;
using astrobot_lio::Vector6;

namespace
{

Pose make_pose(const Vector3 & rotation, const Vector3 & translation)
{
  Pose pose = Pose::Identity();
  pose.linear() = astrobot_lio::exp_so3(rotation);
  pose.translation() = translation;
  return pose;
}

Vector6 random_tangent(std::mt19937 & rng, double rotation, double translation)
{
  std::normal_distribution<double> n(0.0, 1.0);
  Vector6 v;
  for (int i = 0; i < 3; ++i) {
    v[i] = rotation * n(rng);
    v[3 + i] = translation * n(rng);
  }
  return v;
}

Matrix6 information(double rotation_sigma, double translation_sigma)
{
  Matrix6 m = Matrix6::Zero();
  m.block<3, 3>(0, 0) = Matrix3::Identity() / (rotation_sigma * rotation_sigma);
  m.block<3, 3>(3, 3) = Matrix3::Identity() / (translation_sigma * translation_sigma);
  return m;
}

/// A rover loop: `count` keyframes on a circle of the given radius, on rolling ground, with
/// pitch and roll following it.
std::vector<Pose, Eigen::aligned_allocator<Pose>> circle(int count, double radius)
{
  std::vector<Pose, Eigen::aligned_allocator<Pose>> poses;
  for (int i = 0; i < count; ++i) {
    const double a = 2.0 * M_PI * i / count;
    Pose pose = Pose::Identity();
    pose.linear() = (Eigen::AngleAxisd(a + M_PI / 2.0, Vector3::UnitZ()) *
      Eigen::AngleAxisd(0.05 * std::sin(3.0 * a), Vector3::UnitY()) *
      Eigen::AngleAxisd(0.04 * std::cos(2.0 * a), Vector3::UnitX())).toRotationMatrix();
    pose.translation() = Vector3(
      radius * std::cos(a) - radius, radius * std::sin(a), 0.3 * std::sin(2.0 * a));
    poses.push_back(pose);
  }
  return poses;
}

double worst_position_error(
  const PoseGraph & graph, const std::vector<Pose, Eigen::aligned_allocator<Pose>> & truth)
{
  double worst = 0.0;
  for (size_t i = 0; i < truth.size(); ++i) {
    worst = std::max(
      worst, (graph.pose(static_cast<int>(i)).translation() - truth[i].translation()).norm());
  }
  return worst;
}

}  // namespace

TEST(PoseGraph, PlusAndErrorAreInverse)
{
  std::mt19937 rng(1);
  const Pose pose = make_pose(Vector3(0.4, -0.7, 1.9), Vector3(3.0, -2.0, 0.5));
  for (int i = 0; i < 20; ++i) {
    const Vector6 delta = random_tangent(rng, 0.5, 2.0);
    EXPECT_LT(
      (astrobot_lio::pose_error(pose, astrobot_lio::pose_plus(pose, delta)) - delta).norm(),
      1e-9);
  }
}

TEST(PoseGraph, NoiseFreeLoopIsRecoveredExactlyFromAPerturbedStart)
{
  const auto truth = circle(40, 8.0);
  std::mt19937 rng(2);
  PoseGraph graph;
  for (size_t i = 0; i < truth.size(); ++i) {
    graph.add_pose(
      i == 0 ? truth[i] : astrobot_lio::pose_plus(truth[i], random_tangent(rng, 0.1, 0.5)),
      i == 0);
  }
  const Matrix6 info = information(0.01, 0.02);
  for (size_t i = 0; i < truth.size(); ++i) {
    const size_t j = (i + 1) % truth.size();
    graph.add_between(
      static_cast<int>(i), static_cast<int>(j), truth[i].inverse() * truth[j], info);
  }
  const astrobot_lio::SolveReport report = graph.solve();
  EXPECT_TRUE(report.ok);
  EXPECT_LT(report.final_cost, 1e-12);
  EXPECT_LT(worst_position_error(graph, truth), 1e-6);
  EXPECT_EQ(report.variables, 6u * (truth.size() - 1));
  EXPECT_LT((graph.pose(0).matrix() - truth[0].matrix()).norm(), 1e-15);  // fixed: untouched
}

TEST(PoseGraph, LoopClosureRemovesAccumulatedDrift)
{
  // Odometry with noise and a small systematic heading bias, as a front end would give.
  const auto truth = circle(120, 15.0);   // a loop of 94 m
  std::mt19937 rng(3);
  PoseGraph graph;
  const Matrix6 odometry_information = information(0.003, 0.01);
  Pose dead_reckoned = truth[0];
  graph.add_pose(dead_reckoned, true);
  std::vector<Pose, Eigen::aligned_allocator<Pose>> measurements;
  for (size_t i = 0; i + 1 < truth.size(); ++i) {
    Vector6 noise = random_tangent(rng, 0.002, 0.008);
    noise[2] += 0.002;  // heading bias: 0.24 rad over the loop without correction
    const Pose measured = astrobot_lio::pose_plus(truth[i].inverse() * truth[i + 1], noise);
    dead_reckoned = dead_reckoned * measured;
    graph.add_pose(dead_reckoned);
    graph.add_between(
      static_cast<int>(i), static_cast<int>(i + 1), measured, odometry_information);
  }
  const double before = worst_position_error(graph, truth);
  EXPECT_GT(before, 2.0);
  // The rover is back near the start: one accurate closure from the last keyframe to the first.
  const int last = static_cast<int>(truth.size()) - 1;
  graph.add_between(last, 0, truth[last].inverse() * truth[0], information(0.002, 0.01));
  const astrobot_lio::SolveReport report = graph.solve();
  EXPECT_TRUE(report.ok);
  const double after = worst_position_error(graph, truth);
  EXPECT_LT(after, 0.25 * before);
  EXPECT_LT(
    (graph.pose(last).translation() - truth[last].translation()).norm(), 0.05);
}

TEST(PoseGraph, GravityFactorsLevelATiltedMap)
{
  // The front end's frame is tilted by 1.5 degrees (accelerometer bias at start). Each
  // keyframe carries the up direction it measured; no keyframe is fixed in attitude: a weak
  // prior holds position and heading.
  const auto truth = circle(30, 6.0);
  Pose tilt = Pose::Identity();
  tilt.linear() = astrobot_lio::exp_so3(Vector3(0.02, -0.017, 0.0));
  PoseGraph graph;
  for (size_t i = 0; i < truth.size(); ++i) {
    graph.add_pose(tilt * truth[i]);
  }
  Matrix6 weak = information(1.0, 1e-3);
  weak.block<3, 3>(0, 0) = Matrix3::Identity() * 1e-6;
  weak(2, 2) = 1e6;  // heading of the first keyframe (in its own frame, nearly vertical)
  graph.add_prior(0, tilt * truth[0], weak);
  const Matrix6 info = information(0.002, 0.005);
  for (size_t i = 0; i + 1 < truth.size(); ++i) {
    graph.add_between(
      static_cast<int>(i), static_cast<int>(i + 1), truth[i].inverse() * truth[i + 1], info);
  }
  for (size_t i = 0; i < truth.size(); ++i) {
    graph.add_gravity(
      static_cast<int>(i), truth[i].linear().transpose() * Vector3::UnitZ(), 0.002);
  }
  EXPECT_TRUE(graph.solve().ok);
  for (size_t i = 0; i < truth.size(); ++i) {
    const Vector3 up = graph.pose(static_cast<int>(i)).linear() *
      (truth[i].linear().transpose() * Vector3::UnitZ());
    EXPECT_LT(std::acos(std::min(1.0, up.z())), 2e-4) << i;
  }
  // Height differences along the loop are right again (the tilt had bent them).
  const double dz = graph.pose(15).translation().z() - graph.pose(0).translation().z();
  EXPECT_NEAR(dz, truth[15].translation().z() - truth[0].translation().z(), 2e-3);
}

TEST(PoseGraph, LandmarksTieTwoPassesTogether)
{
  // Out and back along a line past five rocks, with drifting odometry and no pose-to-pose
  // closure: the rocks seen on both passes pull the return leg into place.
  std::vector<Pose, Eigen::aligned_allocator<Pose>> truth;
  for (int i = 0; i <= 20; ++i) {
    truth.push_back(make_pose(Vector3::Zero(), Vector3(i, 0, 0)));
  }
  for (int i = 20; i >= 0; --i) {
    truth.push_back(make_pose(Vector3(0, 0, M_PI), Vector3(i, 1.0, 0)));
  }
  std::vector<Vector3> rocks;
  for (int k = 0; k < 5; ++k) {
    rocks.push_back(Vector3(2.0 + 4.0 * k, 3.0 + 0.5 * k, 0.2));
  }
  std::mt19937 rng(4);
  PoseGraph graph;
  Pose dead_reckoned = truth[0];
  graph.add_pose(dead_reckoned, true);
  for (size_t i = 0; i + 1 < truth.size(); ++i) {
    Vector6 noise = random_tangent(rng, 0.002, 0.01);
    noise[2] += 0.004;
    const Pose measured = astrobot_lio::pose_plus(truth[i].inverse() * truth[i + 1], noise);
    dead_reckoned = dead_reckoned * measured;
    graph.add_pose(dead_reckoned);
    graph.add_between(
      static_cast<int>(i), static_cast<int>(i + 1), measured, information(0.004, 0.012));
  }
  const double before = worst_position_error(graph, truth);
  std::normal_distribution<double> n(0.0, 0.02);
  for (size_t k = 0; k < rocks.size(); ++k) {
    int landmark = -1;
    for (size_t i = 0; i < truth.size(); ++i) {
      const Vector3 local = truth[i].inverse() * rocks[k];
      if (local.norm() > 6.0) {continue;}
      const Vector3 measured = local + Vector3(n(rng), n(rng), n(rng));
      if (landmark < 0) {
        landmark = graph.add_landmark(graph.pose(static_cast<int>(i)) * measured);
      }
      graph.add_observation(
        static_cast<int>(i), landmark, measured, Matrix3::Identity() / (0.02 * 0.02));
    }
    ASSERT_GE(landmark, 0);
  }
  EXPECT_TRUE(graph.solve().ok);
  const double after = worst_position_error(graph, truth);
  EXPECT_GT(before, 0.5);
  EXPECT_LT(after, 0.2 * before);
  for (size_t k = 0; k < rocks.size(); ++k) {
    // A rock is known as well as the keyframes that saw it: the far ones carry the drift of
    // the way out, which nothing in this graph can remove.
    EXPECT_LT((graph.landmark(static_cast<int>(k)) - rocks[k]).norm(), after + 0.05) << k;
  }
}

TEST(PoseGraph, AFalseClosureStandsOutAndCanBeDisabled)
{
  const auto truth = circle(60, 10.0);
  std::mt19937 rng(5);
  PoseGraph graph;
  Pose dead_reckoned = truth[0];
  graph.add_pose(dead_reckoned, true);
  for (size_t i = 0; i + 1 < truth.size(); ++i) {
    const Pose measured = astrobot_lio::pose_plus(
      truth[i].inverse() * truth[i + 1], random_tangent(rng, 0.001, 0.005));
    dead_reckoned = dead_reckoned * measured;
    graph.add_pose(dead_reckoned);
    graph.add_between(
      static_cast<int>(i), static_cast<int>(i + 1), measured, information(0.002, 0.008));
  }
  const int good = graph.add_between(
    59, 0, truth[59].inverse() * truth[0],
    information(0.002, 0.01), 3.0);
  // A wrong match: keyframe 30 "recognised" as being 1 m from keyframe 5 (they are 17 m apart).
  const int bad = graph.add_between(
    30, 5, make_pose(Vector3::Zero(), Vector3(1.0, 0.0, 0.0)),
    information(0.002, 0.01), 3.0);
  EXPECT_TRUE(graph.solve().ok);
  // With a robust kernel the false closure is left with a huge residual; the true one is not.
  EXPECT_GT(graph.chi2(bad), 100.0 * 16.8);   // 16.8: chi-square 99 % with 6 degrees of freedom
  EXPECT_LT(graph.chi2(good), 16.8);
  const double with_bad = worst_position_error(graph, truth);
  graph.set_enabled(bad, false);
  EXPECT_TRUE(graph.solve().ok);
  EXPECT_LT(worst_position_error(graph, truth), 0.10);
  EXPECT_LE(worst_position_error(graph, truth), with_bad + 1e-9);
}

TEST(PoseGraph, SolveTimeStaysBoundedOnATwoKilometreGraph)
{
  // 2,000 keyframes (one per metre) in 20 laps of a 100 m loop, each lap closed on the
  // first: the size of a 2 km mission.
  const int per_lap = 100, laps = 20;
  const auto lap = circle(per_lap, 100.0 / (2.0 * M_PI));
  std::mt19937 rng(6);
  PoseGraph graph;
  Pose dead_reckoned = lap[0];
  graph.add_pose(dead_reckoned, true);
  for (int i = 1; i < per_lap * laps; ++i) {
    const Pose & a = lap[(i - 1) % per_lap];
    const Pose & b = lap[i % per_lap];
    const Pose measured = astrobot_lio::pose_plus(
      a.inverse() * b, random_tangent(rng, 0.001, 0.005));
    dead_reckoned = dead_reckoned * measured;
    graph.add_pose(dead_reckoned);
    graph.add_between(i - 1, i, measured, information(0.002, 0.008));
    if (i >= per_lap && i % 10 == 0) {
      graph.add_between(
        i, i % per_lap, Pose::Identity(), information(0.003, 0.02), 3.0);
    }
  }
  const astrobot_lio::SolveReport report = graph.solve();
  std::printf(
    "[pose graph] %zu variables, %zu constraints: %.1f ms, %d iterations, cost %.1f -> %.1f\n",
    report.variables, graph.constraints(), report.solve_ms, report.iterations,
    report.initial_cost, report.final_cost);
  EXPECT_TRUE(report.ok);
  EXPECT_LT(report.solve_ms, 2000.0);
  double worst = 0.0;
  for (int i = 0; i < per_lap * laps; ++i) {
    worst = std::max(
      worst, (graph.pose(i).translation() - lap[i % per_lap].translation()).norm());
  }
  EXPECT_LT(worst, 0.10);
}

TEST(PoseGraph, RejectsBadArguments)
{
  PoseGraph graph;
  graph.add_pose(Pose::Identity(), true);
  graph.add_pose(Pose::Identity());
  EXPECT_THROW(graph.add_between(0, 5, Pose::Identity(), Matrix6::Identity()), std::out_of_range);
  EXPECT_THROW(graph.add_between(0, 0, Pose::Identity(), Matrix6::Identity()), std::out_of_range);
  EXPECT_THROW(
    graph.add_between(0, 1, Pose::Identity(), -Matrix6::Identity()), std::invalid_argument);
  EXPECT_THROW(graph.add_gravity(1, Vector3::Zero(), 0.01), std::invalid_argument);
  EXPECT_THROW(
    graph.add_observation(1, 0, Vector3::Zero(), Matrix3::Identity()),
    std::out_of_range);
  // An empty problem (everything fixed) solves trivially.
  PoseGraph fixed_only;
  fixed_only.add_pose(Pose::Identity(), true);
  EXPECT_TRUE(fixed_only.solve().ok);
}
