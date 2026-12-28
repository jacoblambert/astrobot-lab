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

// Driver of the Isaac Sim RTX LiDAR: raw scans -> the navigation point streams.
//   lidar_rtx/raw (PointCloud2 from Isaac Sim: x y z intensity timestamp channel_id)
//   -> lidar_selected/points  one sweep, every point with its own time (SLAM)
//   -> lidar_selected/chunks  the same sweep in time slices (terrain)
// The crop box and the range limits are applied here.

#include <array>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"

#include "astrobot_lidar_driver/rtx_scan.hpp"

namespace astrobot_lidar_driver
{

namespace
{

using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

PointField field(const char * name, uint32_t offset, uint8_t datatype, uint32_t count)
{
  PointField f;
  f.name = name;
  f.offset = offset;
  f.datatype = datatype;
  f.count = count;
  return f;
}

std::array<double, 3> triple(rclcpp::Node & node, const char * name, std::array<double, 3> value)
{
  const std::vector<double> v = node.declare_parameter(
    name, std::vector<double>(value.begin(), value.end()));
  if (v.size() != 3) {throw std::invalid_argument(std::string(name) + " needs three values");}
  return {{v[0], v[1], v[2]}};
}

}  // namespace

class RtxLidarDriverNode : public rclcpp::Node
{
public:
  explicit RtxLidarDriverNode(const rclcpp::NodeOptions & options)
  : Node("rtx_lidar_driver", options)
  {
    Config config;
    config.crop_min = triple(*this, "crop_min", config.crop_min);
    config.crop_max = triple(*this, "crop_max", config.crop_max);
    config.base_from_lidar = triple(*this, "base_from_lidar", config.base_from_lidar);
    config.min_range = declare_parameter("min_range", config.min_range);
    config.max_range = declare_parameter("max_range", config.max_range);
    const int64_t chunks = declare_parameter("chunks_per_scan", config.chunks_per_scan);
    config.chunks_per_scan = static_cast<int>(chunks);
    config.scan_period = declare_parameter("scan_period", config.scan_period);
    config.intensity_scale = declare_parameter("intensity_scale", config.intensity_scale);
    intensity_scale_ = config.intensity_scale;
    frame_ = declare_parameter<std::string>("frame_id", "vlp16");
    scan_ = std::make_unique<RtxScan>(config);

    // One identity per driver run: the terrain refuses a stream whose identity changes.
    std::random_device device;
    for (uint8_t & byte : capture_) {byte = static_cast<uint8_t>(device());}

    sweep_fields_ = {field("x", 0, PointField::FLOAT32, 1), field("y", 4, PointField::FLOAT32, 1),
      field("z", 8, PointField::FLOAT32, 1), field("intensity", 12, PointField::FLOAT32, 1),
      field("time", 16, PointField::FLOAT64, 1), field("ring", 24, PointField::UINT16, 1),
      field("beam_id", 28, PointField::UINT32, 1)};
    chunk_fields_ = {field("x", 0, PointField::FLOAT32, 1), field("y", 4, PointField::FLOAT32, 1),
      field("z", 8, PointField::FLOAT32, 1), field("depth", 12, PointField::FLOAT32, 1),
      field("intensity", 16, PointField::UINT8, 1), field("sequence", 20, PointField::UINT32, 1),
      field("capture_uuid", 24, PointField::UINT8, 16)};

    sweep_pub_ = create_publisher<PointCloud2>("lidar_selected/points", rclcpp::SensorDataQoS());
    chunk_pub_ = create_publisher<PointCloud2>("lidar_selected/chunks", 16);
    raw_sub_ = create_subscription<PointCloud2>(
      "lidar_rtx/raw", rclcpp::SensorDataQoS(),
      [this](PointCloud2::ConstSharedPtr msg) {on_raw(*msg);});
  }

private:
  void on_raw(const PointCloud2 & msg)
  {
    RawScan raw;
    raw.header_ns = rclcpp::Time(msg.header.stamp).nanoseconds();
    for (const PointField & f : msg.fields) {
      raw.fields.push_back({f.name, f.offset, f.datatype, f.count});
    }
    raw.point_step = msg.point_step;
    raw.width = static_cast<size_t>(msg.width) * msg.height;
    raw.data = msg.data.data();
    raw.size = msg.data.size();
    raw.big_endian = msg.is_bigendian;
    std::string reason;
    if (!scan_->convert(raw, &sweep_, &reason)) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "scan refused: %s", reason.c_str());
      return;
    }
    if (sweep_.points.empty()) {return;}

    PointCloud2 out;
    out.header.frame_id = frame_;
    out.header.stamp = rclcpp::Time(sweep_.stamp_ns, RCL_ROS_TIME);
    out.height = 1;
    out.width = static_cast<uint32_t>(sweep_.points.size());
    out.fields = sweep_fields_;
    out.is_bigendian = false;
    out.is_dense = true;
    out.point_step = kSweepPointStep;
    out.row_step = kSweepPointStep * out.width;
    out.data = encode_sweep(sweep_);
    sweep_pub_->publish(out);

    for (const Chunk & chunk : scan_->chunks(sweep_)) {
      PointCloud2 part;
      part.header.frame_id = frame_;
      part.header.stamp = rclcpp::Time(chunk.stamp_ns, RCL_ROS_TIME);
      part.height = 1;
      part.width = static_cast<uint32_t>(chunk.count);
      part.fields = chunk_fields_;
      part.is_bigendian = false;
      part.is_dense = true;
      part.point_step = kChunkPointStep;
      part.row_step = kChunkPointStep * part.width;
      part.data = encode_chunk(sweep_, chunk, capture_, intensity_scale_);
      chunk_pub_->publish(part);
    }
  }

  std::unique_ptr<RtxScan> scan_;
  Sweep sweep_;
  std::string frame_;
  double intensity_scale_{1.0};
  std::array<uint8_t, 16> capture_{};
  std::vector<PointField> sweep_fields_;
  std::vector<PointField> chunk_fields_;
  rclcpp::Publisher<PointCloud2>::SharedPtr sweep_pub_;
  rclcpp::Publisher<PointCloud2>::SharedPtr chunk_pub_;
  rclcpp::Subscription<PointCloud2>::SharedPtr raw_sub_;
};

rclcpp::Node::SharedPtr make_rtx_lidar_driver(const rclcpp::NodeOptions & options)
{
  return std::make_shared<RtxLidarDriverNode>(options);
}

}  // namespace astrobot_lidar_driver

RCLCPP_COMPONENTS_REGISTER_NODE(astrobot_lidar_driver::RtxLidarDriverNode)
