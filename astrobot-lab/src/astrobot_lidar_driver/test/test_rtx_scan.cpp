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

#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

#include "astrobot_lidar_driver/rtx_scan.hpp"

namespace astrobot_lidar_driver
{

namespace
{

struct Return
{
  float x, y, z, intensity;
  uint64_t time_ns;
  uint32_t channel;
};

struct Raw
{
  std::vector<uint8_t> bytes;
  RawScan scan;
};

/// A raw scan in the layout Isaac Sim publishes (28 bytes per point).
Raw make(const std::vector<Return> & returns, int64_t header_ns)
{
  Raw raw;
  raw.bytes.resize(returns.size() * 28);
  for (size_t i = 0; i < returns.size(); ++i) {
    uint8_t * row = raw.bytes.data() + 28 * i;
    std::memcpy(row, &returns[i].x, 4);
    std::memcpy(row + 4, &returns[i].y, 4);
    std::memcpy(row + 8, &returns[i].z, 4);
    std::memcpy(row + 12, &returns[i].intensity, 4);
    std::memcpy(row + 16, &returns[i].time_ns, 8);
    std::memcpy(row + 24, &returns[i].channel, 4);
  }
  raw.scan.header_ns = header_ns;
  raw.scan.fields = {{"x", 0, 7, 1}, {"y", 4, 7, 1}, {"z", 8, 7, 1}, {"intensity", 12, 7, 1},
    {"timestamp", 16, 6, 2}, {"channel_id", 24, 6, 1}};
  raw.scan.point_step = 28;
  raw.scan.width = returns.size();
  raw.scan.data = raw.bytes.data();
  raw.scan.size = raw.bytes.size();
  return raw;
}

const uint64_t kSensor = 20'400'000'000ull;   // sensor clock at the start of the scan (above 2^32)
const int64_t kOrigin = 1'750'000'000ll;      // ROS clock minus sensor clock

/// Six returns around the rover, one per 16.7 ms slice, ending 50 us before the scan does.
std::vector<Return> ring_of_returns()
{
  std::vector<Return> out;
  for (uint32_t k = 0; k < 6; ++k) {
    const uint64_t t = k == 5 ? 99'950'000ull : k * 16'700'000ull;
    out.push_back({3.0f + k, 0.5f, -0.2f, 1e-5f, kSensor + t, k});
  }
  return out;
}

}  // namespace

// Covers: LDR-01
TEST(RtxScan, DropsTheRoverItselfAndReturnsOutOfRange)
{
  RtxScan scan{Config{}};
  // LiDAR at (0.4, 0, 0.45) in the base frame; the rover box reaches z = 0.26 and |y| = 0.40.
  std::vector<Return> returns = {
    {0.0f, 0.0f, -0.30f, 1e-5f, kSensor, 0},          // straight down onto the deck
    {-0.6f, 0.1f, -0.30f, 1e-5f, kSensor + 1, 1},     // the deck, further back
    {0.2f, 0.0f, 0.10f, 1e-5f, kSensor + 2, 2},       // nearer than the minimum range
    {150.0f, 0.0f, 0.0f, 1e-5f, kSensor + 3, 3},      // beyond the maximum range
    {-0.5f, 0.33f, -0.28f, 1e-5f, kSensor + 3, 3},    // a fender, beside the chassis
    {0.7f, 0.0f, -0.45f, 1e-5f, kSensor + 4, 4},      // ground just ahead of the bumper
    {5.0f, -2.0f, 0.3f, 2e-5f, kSensor + 5, 5}};
  const Raw raw = make(returns, kOrigin + static_cast<int64_t>(kSensor) + 5);
  Sweep sweep;
  std::string reason;
  ASSERT_TRUE(scan.convert(raw.scan, &sweep, &reason)) << reason;
  ASSERT_EQ(sweep.points.size(), 2u);
  EXPECT_EQ(sweep.dropped, 5u);
  EXPECT_FLOAT_EQ(sweep.points[0].x, 0.7f);
  EXPECT_FLOAT_EQ(sweep.points[1].x, 5.0f);
  EXPECT_FLOAT_EQ(sweep.points[1].intensity, 2e-5f);
  EXPECT_EQ(sweep.points[1].ring, 5);
}

// Covers: LDR-02
TEST(RtxScan, StampsTheSweepOnTheRosClockAndEachPointWithItsOffset)
{
  RtxScan scan{Config{}};
  std::vector<Return> returns = ring_of_returns();
  std::swap(returns[1], returns[4]);   // out of time order on the wire
  // The header is stamped when the scan is complete: 50 us after the last return here.
  const int64_t header = kOrigin + static_cast<int64_t>(kSensor) + 100'000'000;
  const Raw raw = make(returns, header);
  Sweep sweep;
  std::string reason;
  ASSERT_TRUE(scan.convert(raw.scan, &sweep, &reason)) << reason;
  ASSERT_EQ(sweep.points.size(), 6u);
  // Offset = header - last point: within one firing of the true clock difference.
  EXPECT_EQ(scan.clock_offset_ns(), kOrigin + 50'000);
  EXPECT_EQ(sweep.stamp_ns, static_cast<int64_t>(kSensor) + kOrigin + 50'000);
  EXPECT_DOUBLE_EQ(sweep.points.front().time, 0.0);
  EXPECT_NEAR(sweep.points.back().time, 0.09995, 1e-12);
  for (size_t i = 1; i < sweep.points.size(); ++i) {
    EXPECT_LT(sweep.points[i - 1].time, sweep.points[i].time);
  }

  // A later scan whose last sector has no return must not move the clock: the smallest
  // difference seen is kept.
  std::vector<Return> sparse = ring_of_returns();
  sparse.pop_back();
  for (Return & r : sparse) {
    r.time_ns += 100'000'000ull;
  }
  const Raw next = make(sparse, header + 100'000'000);
  ASSERT_TRUE(scan.convert(next.scan, &sweep, &reason)) << reason;
  EXPECT_EQ(scan.clock_offset_ns(), kOrigin + 50'000);
  EXPECT_EQ(sweep.stamp_ns, static_cast<int64_t>(kSensor) + 100'000'000 + kOrigin + 50'000);
}

// Covers: LDR-03
TEST(RtxScan, SplitsASweepIntoTimeSlicesInTheTerrainLayout)
{
  RtxScan scan{Config{}};
  std::vector<Return> returns = ring_of_returns();
  returns.erase(returns.begin() + 2);   // the third slice has no return
  returns[0].intensity = 0.0f;          // a return with no measurable intensity is still a return
  const Raw raw = make(returns, kOrigin + static_cast<int64_t>(kSensor) + 100'000'000);
  Sweep sweep;
  std::string reason;
  ASSERT_TRUE(scan.convert(raw.scan, &sweep, &reason)) << reason;
  const std::vector<Chunk> chunks = scan.chunks(sweep);
  ASSERT_EQ(chunks.size(), 5u);
  size_t points = 0;
  for (size_t i = 0; i < chunks.size(); ++i) {
    EXPECT_EQ(chunks[i].sequence, i);
    EXPECT_EQ(chunks[i].first, points);
    points += chunks[i].count;
  }
  EXPECT_EQ(points, sweep.points.size());
  // Slices are a sixth of the scan; each is stamped at its middle. The fourth holds slice 3.
  EXPECT_EQ(chunks[0].stamp_ns - sweep.stamp_ns, 8'333'333);
  EXPECT_EQ(chunks[2].stamp_ns - sweep.stamp_ns, 58'333'333);
  // The next sweep carries on the numbering.
  EXPECT_EQ(scan.chunks(sweep).front().sequence, 5u);

  std::array<uint8_t, 16> capture{};
  capture[0] = 0xab;
  capture[15] = 0xcd;
  const std::vector<uint8_t> wire = encode_chunk(sweep, chunks[0], capture, 1.0e7);
  ASSERT_EQ(wire.size(), 40u);
  float xyz_depth[4];
  std::memcpy(xyz_depth, wire.data(), 16);
  EXPECT_FLOAT_EQ(xyz_depth[0], 3.0f);
  EXPECT_NEAR(xyz_depth[3], std::sqrt(9.0f + 0.25f + 0.04f), 1e-6);
  EXPECT_EQ(wire[16], 1);   // never 0: the terrain reads 0 as "no return"
  uint32_t sequence;
  std::memcpy(&sequence, wire.data() + 20, 4);
  EXPECT_EQ(sequence, 0u);
  EXPECT_EQ(wire[24], 0xab);
  EXPECT_EQ(wire[39], 0xcd);
  EXPECT_EQ(encode_chunk(sweep, chunks[1], capture, 1.0e7)[16], 100);   // 1e-5 x 1e7

  const std::vector<uint8_t> cloud = encode_sweep(sweep);
  ASSERT_EQ(cloud.size(), 32u * sweep.points.size());
  double time;
  std::memcpy(&time, cloud.data() + 32 + 16, 8);
  EXPECT_DOUBLE_EQ(time, sweep.points[1].time);
  uint16_t ring;
  std::memcpy(&ring, cloud.data() + 32 + 24, 2);
  EXPECT_EQ(ring, sweep.points[1].ring);
}

// Covers: LDR-04
TEST(RtxScan, RefusesAScanInAnotherLayout)
{
  RtxScan scan{Config{}};
  Sweep sweep;
  std::string reason;
  const int64_t header = kOrigin + static_cast<int64_t>(kSensor) + 100'000'000;
  {
    Raw raw = make(ring_of_returns(), header);
    raw.scan.fields.erase(raw.scan.fields.begin() + 4);   // no per-point time
    EXPECT_FALSE(scan.convert(raw.scan, &sweep, &reason));
    EXPECT_NE(reason.find("timestamp"), std::string::npos);
  }
  {
    Raw raw = make(ring_of_returns(), header);
    raw.scan.fields[3].datatype = 2;   // intensity as uint8
    EXPECT_FALSE(scan.convert(raw.scan, &sweep, &reason));
  }
  {
    Raw raw = make(ring_of_returns(), header);
    raw.scan.size -= 1;
    EXPECT_FALSE(scan.convert(raw.scan, &sweep, &reason));
    EXPECT_NE(reason.find("buffer"), std::string::npos);
  }
  {
    // An empty scan is not an error.
    Raw raw = make({}, header);
    raw.scan.data = raw.bytes.data();
    EXPECT_TRUE(scan.convert(raw.scan, &sweep, &reason));
    EXPECT_TRUE(sweep.points.empty());
  }
}

}  // namespace astrobot_lidar_driver
