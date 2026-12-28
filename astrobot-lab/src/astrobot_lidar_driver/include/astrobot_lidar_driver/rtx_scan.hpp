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

#ifndef ASTROBOT_LIDAR_DRIVER__RTX_SCAN_HPP_
#define ASTROBOT_LIDAR_DRIVER__RTX_SCAN_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace astrobot_lidar_driver
{

/// Where one field of the raw scan sits in a point (PointCloud2 conventions).
struct RawField
{
  std::string name;
  uint32_t offset{0};
  uint8_t datatype{0};
  uint32_t count{0};
};

/// A raw scan as the Isaac Sim RTX LiDAR publishes it: x y z float32, intensity float32,
/// timestamp (2 x uint32 = nanoseconds on the sensor's clock), channel_id uint32.
struct RawScan
{
  int64_t header_ns{0};   ///< header stamp, ROS clock: the end of the scan
  std::vector<RawField> fields;
  uint32_t point_step{0};
  size_t width{0};
  const uint8_t * data{nullptr};
  size_t size{0};
  bool big_endian{false};
};

struct Config
{
  /// Returns inside this box (base frame, m) are the rover itself: chassis, wheels and fenders,
  /// down to the ground under it. The RTX LiDAR sees every visible part (measured: fender
  /// returns out to |y| = 0.344 m), where the PhysX rays only met the chassis collider.
  std::array<double, 3> crop_min{{-0.56, -0.40, -0.25}};
  std::array<double, 3> crop_max{{0.56, 0.40, 0.26}};
  /// LiDAR origin in the base frame, m (the mount has no rotation).
  std::array<double, 3> base_from_lidar{{0.4, 0.0, 0.45}};
  double min_range{0.5};      ///< m
  double max_range{100.0};    ///< m
  int chunks_per_scan{6};
  double scan_period{0.1};    ///< s
  /// The terrain reads intensity as uint8 and treats 0 as "no return": raw intensity times this,
  /// clamped to 1..255.
  double intensity_scale{1.0e7};
};

struct Point
{
  float x, y, z, intensity;
  double time;      ///< s after the sweep's stamp
  uint16_t ring;
};

struct Sweep
{
  int64_t stamp_ns{0};          ///< first return, ROS clock
  std::vector<Point> points;    ///< in time order
  size_t dropped{0};
};

struct Chunk
{
  int64_t stamp_ns{0};
  uint32_t sequence{0};
  size_t first{0};   ///< index into Sweep::points
  size_t count{0};
};

/// Turns raw scans into sweeps. The sensor stamps its points on its own clock; the offset to
/// the ROS clock is the smallest (header stamp - last point time) seen, as the header is stamped
/// when the scan is complete.
class RtxScan
{
public:
  explicit RtxScan(const Config & config);

  /// False with `reason` set when the scan is refused. An empty sweep (all cropped) is not an
  /// error.
  bool convert(const RawScan & raw, Sweep * sweep, std::string * reason);

  /// Splits a sweep into time slices with consecutive sequence numbers; empty slices are left
  /// out and take no number.
  std::vector<Chunk> chunks(const Sweep & sweep);

  int64_t clock_offset_ns() const {return offset_ns_;}

private:
  Config config_;
  bool have_offset_{false};
  int64_t offset_ns_{0};
  uint32_t next_sequence_{0};
};

/// Wire layouts of the navigation streams (little endian).
/// Sweep: x y z intensity float32, time float64 @16, ring uint16 @24, beam_id uint32 @28.
constexpr uint32_t kSweepPointStep = 32;
/// Chunk: x y z depth float32, intensity uint8 @16, sequence uint32 @20, capture uuid @24.
constexpr uint32_t kChunkPointStep = 40;

std::vector<uint8_t> encode_sweep(const Sweep & sweep);
std::vector<uint8_t> encode_chunk(
  const Sweep & sweep, const Chunk & chunk, const std::array<uint8_t, 16> & capture,
  double intensity_scale);

}  // namespace astrobot_lidar_driver

#endif  // ASTROBOT_LIDAR_DRIVER__RTX_SCAN_HPP_
