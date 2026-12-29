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

// Temporary (0.2 stage 1): lets the 0.1 terrain, transform node, mission and evaluation run on
// astrobot_lio. It turns the estimator's sweeps into what GLIM and the 0.1 supervisor gave:
//   - slam/pose_corrected: the IMU pose in the map at the end of every registered sweep;
//   - slam_raw/revisions: one ODOM frame per sweep, never revised (the 0.1 terrain faults on
//     any change of a past pose, so a loop closure shows as a step between two frames);
//   - slam/reset_map: called before the first frame and after every break in the pose stream
//     (odometry restart, new estimator, gap), each with a new epoch for the terrain.
// It goes away with the 0.1 terrain (roadmap 0.2, M4).

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "astrobot_interfaces/msg/keyframe_correction.hpp"
#include "astrobot_interfaces/msg/registered_sweep.hpp"
#include "astrobot_interfaces/msg/slam_revision.hpp"
#include "astrobot_interfaces/srv/reset_map.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"

namespace astrobot_localization
{

namespace
{

using Pose = Eigen::Isometry3d;

/// x y z roll pitch yaw (m, rad; yaw then pitch then roll), as astrobot_lio takes them.
bool pose_from_parameter(const std::vector<double> & v, Pose * out)
{
  if (v.size() != 6) {return false;}
  for (const double x : v) {
    if (!std::isfinite(x)) {return false;}
  }
  *out = Pose::Identity();
  out->linear() = (Eigen::AngleAxisd(v[5], Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(v[4], Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(v[3], Eigen::Vector3d::UnitX())).toRotationMatrix();
  out->translation() = Eigen::Vector3d(v[0], v[1], v[2]);
  return true;
}

Pose from_msg(const geometry_msgs::msg::Pose & msg)
{
  Pose out = Pose::Identity();
  const auto & q = msg.orientation;
  out.linear() = Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized().toRotationMatrix();
  out.translation() = Eigen::Vector3d(msg.position.x, msg.position.y, msg.position.z);
  return out;
}

geometry_msgs::msg::Pose to_msg(const Pose & pose)
{
  geometry_msgs::msg::Pose msg;
  const Eigen::Quaterniond q(pose.linear());
  msg.position.x = pose.translation().x();
  msg.position.y = pose.translation().y();
  msg.position.z = pose.translation().z();
  msg.orientation.x = q.x();
  msg.orientation.y = q.y();
  msg.orientation.z = q.z();
  msg.orientation.w = q.w();
  return msg;
}

}  // namespace

class LioAdapter : public rclcpp::Node
{
public:
  LioAdapter()
  : Node("lio_adapter")
  {
    Pose base_from_lidar;
    if (!pose_from_parameter(
        declare_parameter("base_from_imu", std::vector<double>{}), &base_from_imu_) ||
      !pose_from_parameter(
        declare_parameter("base_from_lidar", std::vector<double>{}), &base_from_lidar))
    {
      throw std::invalid_argument(
              "'base_from_imu' and 'base_from_lidar' must be set: x y z roll pitch yaw");
    }
    imu_from_lidar_ = to_msg(base_from_imu_.inverse() * base_from_lidar);
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    max_gap_ = declare_parameter("max_gap", 0.2);
    // false when the 0.1 terrain does not run (terrain:=groundmap): nothing has to be reset
    // before the poses can flow.
    reset_terrain_ = declare_parameter("reset_terrain", true);

    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("slam/pose_corrected", 10);
    revision_pub_ = create_publisher<astrobot_interfaces::msg::SlamRevision>(
      "slam_raw/revisions", rclcpp::QoS(100).reliable().transient_local());
    reset_client_ = create_client<astrobot_interfaces::srv::ResetMap>("slam/reset_map");
    correction_sub_ = create_subscription<astrobot_interfaces::msg::KeyframeCorrection>(
      "lio/keyframe_correction", rclcpp::QoS(200).reliable(),
      [this](const astrobot_interfaces::msg::KeyframeCorrection & msg) {
        map_from_odom_ = from_msg(msg.map_from_odom);
      });
    sweep_sub_ = create_subscription<astrobot_interfaces::msg::RegisteredSweep>(
      "lio/registered_sweep", rclcpp::QoS(10),
      [this](const astrobot_interfaces::msg::RegisteredSweep & msg) {on_sweep(msg);});
  }

private:
  enum class Stream {NONE, RESETTING, OPEN};

  void on_sweep(const astrobot_interfaces::msg::RegisteredSweep & msg)
  {
    const double stamp = rclcpp::Time(msg.header.stamp).seconds();
    // A break in the pose stream: the terrain must start again (its poses cannot be revised
    // and it refuses to bridge a gap).
    const bool broken = stream_ == Stream::OPEN &&
      (msg.epoch != lio_epoch_ || msg.sweep_id <= sweep_id_ || !(stamp > stamp_) ||
      stamp - stamp_ > max_gap_);
    if (stream_ == Stream::NONE || broken) {
      if (broken) {
        RCLCPP_WARN(
          get_logger(), "pose stream broken (epoch %lu -> %lu, %.2f s): resetting the terrain",
          static_cast<unsigned long>(lio_epoch_), static_cast<unsigned long>(msg.epoch),  // NOLINT
          stamp - stamp_);
      }
      stream_ = Stream::NONE;
      if (!reset_terrain_) {
        ++terrain_epoch_;
        opened_ = true;
        stream_ = Stream::RESETTING;
        return;
      }
      if (!reset_client_->service_is_ready()) {return;}
      auto request = std::make_shared<astrobot_interfaces::srv::ResetMap::Request>();
      request->epoch = ++terrain_epoch_;
      request->minimum_stamp = msg.header.stamp;
      const uint64_t epoch = terrain_epoch_;
      stream_ = Stream::RESETTING;
      reset_client_->async_send_request(
        request,
        [this, epoch](rclcpp::Client<astrobot_interfaces::srv::ResetMap>::SharedFuture future) {
          if (epoch != terrain_epoch_ || stream_ != Stream::RESETTING) {return;}
          const auto response = future.get();
          if (response->success) {
            opened_ = true;
          } else {
            RCLCPP_ERROR(get_logger(), "terrain reset refused: %s", response->reason.c_str());
            stream_ = Stream::NONE;
          }
        });
      return;
    }
    if (stream_ == Stream::RESETTING) {
      if (!opened_) {return;}
      opened_ = false;
      stream_ = Stream::OPEN;
      revision_ = 0;
      session_ = "lio-" + std::to_string(terrain_epoch_);
    }
    lio_epoch_ = msg.epoch;
    sweep_id_ = msg.sweep_id;
    stamp_ = stamp;

    const Pose map_from_imu = map_from_odom_ * from_msg(msg.odom_from_body) * base_from_imu_;
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = msg.header.stamp;
    pose.header.frame_id = map_frame_;
    pose.pose = to_msg(map_from_imu);
    pose_pub_->publish(pose);

    astrobot_interfaces::msg::SlamRevision revision;
    revision.header = pose.header;
    revision.session_id = session_;
    revision.localization_epoch = terrain_epoch_;
    revision.revision = ++revision_;
    revision.parent_revision = revision_ - 1;
    revision.kind = astrobot_interfaces::msg::SlamRevision::ODOM;
    revision.full_snapshot = false;
    revision.frames.resize(1);
    revision.frames[0].frame_id = static_cast<int64_t>(revision_);
    revision.frames[0].measurement_stamp = msg.header.stamp;
    revision.frames[0].submap_id = -1;
    revision.frames[0].map_from_imu = pose.pose;
    revision.frames[0].imu_from_lidar = imu_from_lidar_;
    revision.frames[0].deskew_recomputed = false;
    revision_pub_->publish(revision);
  }

  Pose base_from_imu_{Pose::Identity()};
  geometry_msgs::msg::Pose imu_from_lidar_;
  std::string map_frame_;
  double max_gap_{0.2};
  bool reset_terrain_{true};
  Pose map_from_odom_{Pose::Identity()};
  Stream stream_{Stream::NONE};
  bool opened_{false};
  uint64_t terrain_epoch_{0};
  uint64_t lio_epoch_{0};
  uint64_t sweep_id_{0};
  double stamp_{0.0};
  uint64_t revision_{0};
  std::string session_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<astrobot_interfaces::msg::SlamRevision>::SharedPtr revision_pub_;
  rclcpp::Client<astrobot_interfaces::srv::ResetMap>::SharedPtr reset_client_;
  rclcpp::Subscription<astrobot_interfaces::msg::KeyframeCorrection>::SharedPtr correction_sub_;
  rclcpp::Subscription<astrobot_interfaces::msg::RegisteredSweep>::SharedPtr sweep_sub_;
};

}  // namespace astrobot_localization

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<astrobot_localization::LioAdapter>());
  rclcpp::shutdown();
  return 0;
}
