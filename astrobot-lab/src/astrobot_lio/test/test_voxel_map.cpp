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

// Covers: LIO-005, LIO-006

#include <gtest/gtest.h>

#include <algorithm>
#include <random>
#include <vector>

#include "astrobot_lio/voxel_map.hpp"

using astrobot_lio::VoxelMap;
using astrobot_lio::VoxelMapConfig;
using Eigen::Vector3f;

TEST(VoxelMap, NearestMatchesBruteForce)
{
  VoxelMapConfig config;
  config.min_spacing = 0.0;
  config.points_per_voxel = 40;
  VoxelMap map(config);
  std::mt19937 rng(5);
  std::uniform_real_distribution<float> u(-3.0f, 3.0f);
  std::vector<Vector3f> stored;
  for (int i = 0; i < 4000; ++i) {
    const Vector3f p(u(rng), u(rng), 0.3f * u(rng));
    if (map.insert(p)) {stored.push_back(p);}
  }
  ASSERT_GT(stored.size(), 3500u);
  EXPECT_EQ(map.points(), stored.size());
  for (int q = 0; q < 300; ++q) {
    const Vector3f query(u(rng), u(rng), 0.3f * u(rng));
    Vector3f found[5];
    float d2[5];
    const int n = map.nearest(query, 5, 0.5f, found, d2);
    std::vector<float> all;
    for (const auto & p : stored) {
      const float d = (p - query).squaredNorm();
      if (d <= 0.25f) {all.push_back(d);}
    }
    std::sort(all.begin(), all.end());
    ASSERT_EQ(n, static_cast<int>(std::min<size_t>(5, all.size())));
    for (int i = 0; i < n; ++i) {
      EXPECT_FLOAT_EQ(d2[i], all[i]);
      EXPECT_FLOAT_EQ((found[i] - query).squaredNorm(), d2[i]);
    }
  }
}

TEST(VoxelMap, ThinsDensePointsAndCapsAVoxel)
{
  VoxelMapConfig config;
  config.min_spacing = 0.1;
  config.points_per_voxel = 6;
  VoxelMap map(config);
  EXPECT_TRUE(map.insert(Vector3f(0.20f, 0.20f, 0.20f)));
  EXPECT_FALSE(map.insert(Vector3f(0.25f, 0.20f, 0.20f)));  // 5 cm from the first
  EXPECT_TRUE(map.insert(Vector3f(0.35f, 0.20f, 0.20f)));
  int kept = 2;
  for (int i = 0; i < 50; ++i) {
    kept += map.insert(Vector3f(0.02f + 0.0095f * i, 0.45f - 0.009f * i, 0.4f)) ? 1 : 0;
  }
  EXPECT_EQ(kept, 6);
  EXPECT_EQ(map.voxels(), 1u);
  EXPECT_FALSE(map.insert(Vector3f(NAN, 0.0f, 0.0f)));
  EXPECT_FALSE(map.insert(Vector3f(1e9f, 0.0f, 0.0f)));
  // Negative coordinates land in their own voxels.
  EXPECT_TRUE(map.insert(Vector3f(-0.01f, -0.01f, -0.01f)));
  EXPECT_EQ(map.voxels(), 2u);
}

TEST(VoxelMap, RefusesNewVoxelsWhenFullAndRecoversAfterTrim)
{
  VoxelMapConfig config;
  config.capacity = 1000;
  config.keep_radius = 10.0;
  VoxelMap map(config);
  // A strip 0.5 m wide along x: one voxel per point.
  int accepted = 0;
  for (int i = 0; i < 1500; ++i) {
    accepted += map.insert(Vector3f(0.5f * i + 0.25f, 0.25f, 0.25f)) ? 1 : 0;
  }
  EXPECT_EQ(accepted, 1000);
  EXPECT_EQ(map.voxels(), 1000u);
  EXPECT_EQ(map.refused_full(), 500u);
  // A point in an existing voxel is still accepted when the map is full.
  EXPECT_TRUE(map.insert(Vector3f(0.4f, 0.4f, 0.4f)));
  map.trim(Vector3f(495.0f, 0.0f, 0.0f));
  EXPECT_LE(map.voxels(), 31u);  // +/- 10 m at 0.5 m, up to x = 500
  EXPECT_GE(map.voxels(), 28u);
  EXPECT_EQ(map.points(), map.voxels());
  Vector3f found[1];
  float d2[1];
  EXPECT_EQ(map.nearest(Vector3f(0.3f, 0.3f, 0.3f), 1, 0.5f, found, d2), 0);  // trimmed away
  EXPECT_EQ(map.nearest(Vector3f(495.2f, 0.2f, 0.2f), 1, 0.5f, found, d2), 1);
  for (int i = 1000; i < 1500; ++i) {
    EXPECT_TRUE(map.insert(Vector3f(0.5f * i + 0.25f, 0.25f, 0.25f)));
  }
}

TEST(VoxelMap, LongDriveKeepsABoundedMap)
{
  // 2 km in a straight line with a 20 m wide swath: the map never exceeds its capacity and
  // never refuses a point, because the caller trims as it goes.
  VoxelMapConfig config;
  config.capacity = 1u << 14;
  config.keep_radius = 30.0;
  VoxelMap map(config);
  std::mt19937 rng(9);
  std::uniform_real_distribution<float> u(-10.0f, 10.0f);
  size_t most = 0;
  for (int step = 0; step < 2000; ++step) {
    const float x = static_cast<float>(step);
    for (int i = 0; i < 300; ++i) {
      map.insert(Vector3f(x + u(rng), u(rng), 0.0f));
    }
    if (step % 5 == 0) {map.trim(Vector3f(x, 0.0f, 0.0f));}
    most = std::max(most, map.voxels());
  }
  EXPECT_EQ(map.refused_full(), 0u);
  EXPECT_LT(most, config.capacity);
  EXPECT_GT(most, 2000u);
}
