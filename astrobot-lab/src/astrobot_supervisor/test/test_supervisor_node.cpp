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

// The supervisor hosting the real estimator, fed through its topics from the synthetic world.
// Covers: LOC-04, LOC-07, LOC-10

#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "astrobot_interfaces/msg/lio_status.hpp"
#include "astrobot_interfaces/msg/localization_status.hpp"
#include "astrobot_sim_lite/sensors.hpp"
#include "astrobot_supervisor/supervisor_node.hpp"
#include "astrobot_testing/harness.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

using astrobot_interfaces::msg::LioStatus;
using astrobot_interfaces::msg::LocalizationStatus;
using astrobot_sim_lite::Segment;
using diagnostic_msgs::msg::DiagnosticStatus;
using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;
using namespace std::chrono_literals;  // NOLINT(build/namespaces)

namespace
{

const double kTimeBase = 1000.0;   // stamps are sensor time, far from zero

builtin_interfaces::msg::Time stamp_of(double t)
{
  builtin_interfaces::msg::Time stamp;
  stamp.sec = static_cast<int32_t>(std::floor(t));
  stamp.nanosec = static_cast<uint32_t>(std::round((t - std::floor(t)) * 1e9));
  return stamp;
}

/// The first `count` points of a sweep as the rover's driver publishes them.
PointCloud2 cloud_of(const astrobot_sim_lite::Sweep & sweep, size_t count)
{
  PointCloud2 cloud;
  cloud.header.stamp = stamp_of(kTimeBase + sweep.t_start);
  cloud.header.frame_id = "lidar";
  cloud.height = 1;
  cloud.width = static_cast<uint32_t>(count);
  cloud.point_step = 32;
  cloud.row_step = cloud.point_step * cloud.width;
  cloud.is_dense = true;
  const auto field = [](const char * name, uint32_t offset, uint8_t type) {
    PointField f;
    f.name = name;
    f.offset = offset;
    f.datatype = type;
    f.count = 1;
    return f;
  };
  cloud.fields = {field("x", 0, PointField::FLOAT32), field("y", 4, PointField::FLOAT32),
    field("z", 8, PointField::FLOAT32), field("intensity", 12, PointField::FLOAT32),
    field("time", 16, PointField::FLOAT64)};
  cloud.data.assign(cloud.row_step, 0);
  for (size_t i = 0; i < count; ++i) {
    uint8_t * p = cloud.data.data() + 32 * i;
    std::memcpy(p, &sweep.xyz[3 * i], 12);
    const double offset = sweep.offset[i];
    std::memcpy(p + 16, &offset, 8);
  }
  return cloud;
}

Eigen::Isometry3d base_from_imu()
{
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.linear() = Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  t.translation() = Eigen::Vector3d(0.264, 0.0173, 0.2625);
  return t;
}

/// A rover on a rock field, its sensors, and the supervisor under test with its estimator.
class Rover
{
public:
  explicit Rover(const std::vector<Segment> & segments)
  {
    astrobot_sim_lite::WorldConfig config;
    config.waves.push_back({0.05, 0.40, 0.13, 0.3});
    config.waves.push_back({0.03, -0.17, 0.45, 1.1});
    astrobot_sim_lite::RockFieldConfig field;
    field.seed = 81;
    field.count = 150;
    field.keep_out.push_back(Eigen::Vector3d(30.0, 30.0, 1.5));
    config.rocks = astrobot_sim_lite::make_rock_field(config, field);
    world_ = std::make_unique<astrobot_sim_lite::World>(config);
    trajectory_ = std::make_unique<astrobot_sim_lite::Trajectory>(
      *world_, astrobot_sim_lite::plan_path(
        30.0, 30.0, 0.0, segments, astrobot_sim_lite::MotionLimits()));
    astrobot_sim_lite::ImuConfig imu;
    imu.base_from_imu = base_from_imu();
    imu.gyro_noise = 1e-3;
    imu.accel_noise = 1e-2;
    imu.gyro_bias = Eigen::Vector3d(2e-3, -1e-3, 1.5e-3);
    imu.accel_bias = Eigen::Vector3d(0.02, -0.01, 0.015);
    imu.gyro_bias_walk = 1e-5;
    imu.accel_bias_walk = 1e-4;
    imu_ = astrobot_sim_lite::simulate_imu(*trajectory_, imu);
    astrobot_sim_lite::LidarConfig lidar;
    lidar.range_noise = 0.01;
    lidar.column_stride = 4;
    lidar_ = std::make_unique<astrobot_sim_lite::Lidar>(lidar);

    const Eigen::Vector3d at = lidar.base_from_lidar.translation();
    const std::vector<rclcpp::Parameter> parameters = {
      rclcpp::Parameter("gravity", astrobot_sim_lite::kLunarGravity),
      rclcpp::Parameter(
        "base_from_imu", std::vector<double>{0.264, 0.0173, 0.2625, 0.0, 0.0, M_PI}),
      rclcpp::Parameter(
        "base_from_lidar", std::vector<double>{at.x(), at.y(), at.z(), 0.0, 0.0, 0.0}),
      rclcpp::Parameter("max_speed", 0.25)};
    node = astrobot_supervisor::make_supervisor_node(
      astrobot_testing::Harness::sim_time_options(),
      astrobot_supervisor::lio_factory(parameters));
    harness.add(node);
    status = harness.record<LocalizationStatus>("localization/status", rclcpp::QoS(1000));
    lio = harness.record<LioStatus>("lio/status", rclcpp::QoS(1000));
    tf = harness.record<tf2_msgs::msg::TFMessage>("/tf", rclcpp::QoS(1000));
    imu_pub_ = harness.publisher<sensor_msgs::msg::Imu>("imu", rclcpp::QoS(400));
    points_pub_ = harness.publisher<PointCloud2>("points", rclcpp::QoS(5));
    terrain_pub = harness.publisher<DiagnosticStatus>("terrain/health", rclcpp::QoS(10));
    harness.set_time(kTimeBase);
  }

  bool connected()
  {
    return harness.spin_until(
      [&] {
        return imu_pub_->get_subscription_count() == 1 &&
               points_pub_->get_subscription_count() == 1;
      }, 10s);
  }

  /// Drive until trajectory time `until`. Between `blind_from` and `blind_to` the LiDAR sees
  /// next to nothing. False when the estimator stops answering.
  bool drive(double until, double blind_from = -1.0, double blind_to = -1.0)
  {
    for (; sweep_ < lidar_->sweeps(*trajectory_); ++sweep_) {
      const astrobot_sim_lite::Sweep sweep = lidar_->sweep(*world_, *trajectory_, sweep_);
      if (sweep.t_end > until) {return true;}
      while (next_imu_ < imu_.size() && imu_[next_imu_].t <= sweep.t_end + 1e-9) {
        sensor_msgs::msg::Imu m;
        m.header.stamp = stamp_of(kTimeBase + imu_[next_imu_].t);
        m.angular_velocity.x = imu_[next_imu_].gyro.x();
        m.angular_velocity.y = imu_[next_imu_].gyro.y();
        m.angular_velocity.z = imu_[next_imu_].gyro.z();
        m.linear_acceleration.x = imu_[next_imu_].accel.x();
        m.linear_acceleration.y = imu_[next_imu_].accel.y();
        m.linear_acceleration.z = imu_[next_imu_].accel.z();
        imu_pub_->publish(m);
        ++next_imu_;
      }
      harness.spin_for(3ms);   // the IMU first, as on the rover
      const bool blind = sweep.t_start >= blind_from && sweep.t_start < blind_to;
      const size_t before = lio->size();
      points_pub_->publish(cloud_of(sweep, blind ? 3 : sweep.size()));
      if (!harness.spin_until([&] {return lio->size() > before;}, 5s)) {return false;}
      // Ahead of the sensor stamps by what a test ran the clock on while the rover stood.
      harness.set_time(kTimeBase + waited_ + sweep.t_end);
      harness.spin_for(25ms);   // one supervision step at least
    }
    return true;
  }

  /// Let the clock run, at about real time, until the condition holds.
  template<typename Condition>
  bool run_clock_until(Condition condition, std::chrono::milliseconds timeout)
  {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < end) {
      if (condition()) {return true;}
      waited_ += 0.02;
      harness.set_time(harness.time() + 0.02);
      harness.spin_for(15ms);
    }
    return condition();
  }

  double duration() const {return lidar_->sweeps(*trajectory_) * 0.1;}
  double waited_{0.0};

  astrobot_testing::Harness harness;
  std::shared_ptr<rclcpp::Node> node;
  std::shared_ptr<astrobot_testing::Recorder<LocalizationStatus>> status;
  std::shared_ptr<astrobot_testing::Recorder<LioStatus>> lio;
  std::shared_ptr<astrobot_testing::Recorder<tf2_msgs::msg::TFMessage>> tf;
  rclcpp::Publisher<DiagnosticStatus>::SharedPtr terrain_pub;

private:
  std::unique_ptr<astrobot_sim_lite::World> world_;
  std::unique_ptr<astrobot_sim_lite::Trajectory> trajectory_;
  std::vector<astrobot_sim_lite::ImuSample> imu_;
  std::unique_ptr<astrobot_sim_lite::Lidar> lidar_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<PointCloud2>::SharedPtr points_pub_;
  size_t next_imu_{0};
  int sweep_{0};
};

/// One line per change of state or reason.
void print(const std::vector<LocalizationStatus> & all)
{
  for (size_t i = 0; i < all.size(); ++i) {
    if (i > 0 && all[i].state == all[i - 1].state && all[i].reason == all[i - 1].reason &&
      all[i].epoch == all[i - 1].epoch) {continue;}
    std::printf(
      "[supervisor] t %7.2f  state %d  epoch %lu  motion %d  recovery %d  error %.2f  %s\n",
      rclcpp::Time(all[i].header.stamp).seconds() - kTimeBase, all[i].state,
      static_cast<unsigned long>(all[i].epoch), all[i].motion_permitted,  // NOLINT
      all[i].recovery, all[i].position_error, all[i].reason.c_str());
  }
}

/// Index of the first status from `from` on that satisfies `test`, or -1.
template<typename Test>
int find(const std::vector<LocalizationStatus> & all, int from, Test test)
{
  for (size_t i = static_cast<size_t>(std::max(0, from)); i < all.size(); ++i) {
    if (test(all[i])) {return static_cast<int>(i);}
  }
  return -1;
}

}  // namespace

class SupervisorNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
};

TEST_F(SupervisorNodeTest, HoldsWhenTheEstimatorIsLostAndResumesOnceRelocalised)
{
  // The rover drives, stops, and its LiDAR sees next to nothing for 2.5 s. The odometry gives
  // up and restarts standing still; the supervisor holds motion meanwhile, asks for a look
  // around once the new run tracks, and is healthy again when a closure ties it to the map.
  // Speed 0.18 m/s: the stop begins near 42 s.
  Rover rover({Segment::stop(2.0), Segment::line(3.0), Segment::arc(2.0, 3.0), Segment::line(2.0),
      Segment::stop(9.0), Segment::line(5.0), Segment::stop(1.0)});
  ASSERT_TRUE(rover.connected());
  ASSERT_TRUE(rover.drive(1e9, 44.5, 47.0));
  const auto & all = rover.status->messages();
  ASSERT_FALSE(all.empty());
  print(all);
  if (std::getenv("SUPERVISOR_TRACE") != nullptr) {
    const auto & reports = rover.lio->messages();
    for (size_t i = 1; i < reports.size(); ++i) {
      const auto & m = reports[i];
      if (m.state == reports[i - 1].state && m.reason == reports[i - 1].reason &&
        m.closures_accepted == reports[i - 1].closures_accepted) {continue;}
      std::printf(
        "[lio] t %7.2f  state %d  epoch %lu  matched %u  keyframes %u  closures %u  %s\n",
        rclcpp::Time(m.header.stamp).seconds() - kTimeBase, m.state,
        static_cast<unsigned long>(m.epoch), m.matched_points, m.keyframes,  // NOLINT
        m.closures_accepted, m.reason.c_str());
    }
  }

  const int healthy = find(
    all, 0, [](const LocalizationStatus & m) {
      return m.state == LocalizationStatus::HEALTHY && m.motion_permitted;
    });
  ASSERT_GE(healthy, 0);
  EXPECT_EQ(all[healthy].epoch, 1u);
  EXPECT_EQ(all[healthy].reason, "validated");
  // Before that, nothing permitted motion.
  for (int i = 0; i < healthy; ++i) {
    EXPECT_FALSE(all[i].motion_permitted) << i;
  }

  const int lost = find(
    all, healthy, [](const LocalizationStatus & m) {
      return m.state == LocalizationStatus::STOPPING;
    });
  ASSERT_GE(lost, 0);
  EXPECT_EQ(all[lost].reason, "estimator_lost");
  EXPECT_FALSE(all[lost].motion_permitted);
  EXPECT_EQ(all[lost].recovery, LocalizationStatus::RECOVERY_STOP);

  const int restarted = find(
    all, lost, [](const LocalizationStatus & m) {
      return m.state == LocalizationStatus::REINITIALIZING;
    });
  ASSERT_GE(restarted, 0);
  EXPECT_EQ(all[restarted].epoch, 2u);

  // Healthy again once a closure ties the new run to the map. Until then motion is permitted
  // only to look for known ground; here the closure comes while the rover is still held.
  const int tied = find(
    all, restarted, [](const LocalizationStatus & m) {
      return m.state == LocalizationStatus::HEALTHY;
    });
  ASSERT_GE(tied, 0);
  for (int i = lost; i < tied; ++i) {
    if (!all[i].motion_permitted) {continue;}
    EXPECT_EQ(all[i].reason, "relocalising") << i;
    EXPECT_EQ(all[i].recovery, LocalizationStatus::RECOVERY_LOOK_AROUND) << i;
  }
  for (int i = lost; i < restarted + 5; ++i) {
    EXPECT_FALSE(all[i].motion_permitted) << i;
  }
  EXPECT_EQ(rover.lio->last().closures_accepted, 1u);
  EXPECT_EQ(rover.lio->last().epoch, 2u);
  EXPECT_EQ(all.back().state, LocalizationStatus::HEALTHY);
  EXPECT_TRUE(all.back().motion_permitted);
  EXPECT_EQ(all.back().recovery, LocalizationStatus::RECOVERY_NONE);
  EXPECT_LT(all.back().position_error, 0.2f);
  EXPECT_EQ(all.back().epoch, 2u);
  for (const auto & m : all) {
    EXPECT_NE(m.state, LocalizationStatus::FAULTED);
    // The new run never claimed to track, and then to be lost, before it had its attitude.
    if (m.epoch == 2u) {EXPECT_NE(m.reason, "estimator_lost");}
  }

  // map -> odom comes with a pose only: stamps never repeat, and none falls where the
  // estimator had no pose (while it looked for its attitude again).
  std::vector<double> silent;
  for (const auto & m : rover.lio->messages()) {
    if (m.state == LioStatus::INITIALIZING) {
      silent.push_back(rclcpp::Time(m.header.stamp).seconds());
    }
  }
  ASSERT_GT(silent.size(), 10u);
  double last_stamp = 0.0;
  int transforms = 0;
  for (const auto & m : rover.tf->messages()) {
    for (const auto & transform : m.transforms) {
      if (transform.header.frame_id != "map" || transform.child_frame_id != "odom") {continue;}
      const double stamp = rclcpp::Time(transform.header.stamp).seconds();
      EXPECT_GT(stamp, last_stamp);
      last_stamp = stamp;
      ++transforms;
      for (const double t : silent) {
        EXPECT_GT(std::abs(stamp - t), 1e-6);
      }
    }
  }
  EXPECT_GT(transforms, 400);
}

TEST_F(SupervisorNodeTest, TerrainFaultResetAndTeardown)
{
  Rover rover({Segment::stop(2.0), Segment::line(1.5), Segment::stop(14.0)});
  ASSERT_TRUE(rover.connected());
  ASSERT_TRUE(rover.drive(11.0));
  ASSERT_EQ(rover.status->last().state, LocalizationStatus::HEALTHY);
  ASSERT_TRUE(rover.status->last().motion_permitted);

  // A terrain fault holds motion and its reason is passed on; it clears with the fault.
  DiagnosticStatus fault;
  fault.level = DiagnosticStatus::ERROR;
  fault.name = "terrain";
  fault.message = "tile_capacity";
  rover.terrain_pub->publish(fault);
  ASSERT_TRUE(
    rover.run_clock_until(
      [&] {return rover.status->last().reason == "terrain:tile_capacity";}, 2s));
  EXPECT_FALSE(rover.status->last().motion_permitted);
  EXPECT_EQ(rover.status->last().state, LocalizationStatus::DEGRADED);
  fault.level = DiagnosticStatus::OK;
  fault.message = "";
  rover.terrain_pub->publish(fault);
  ASSERT_TRUE(rover.drive(11.5));
  EXPECT_EQ(rover.status->last().state, LocalizationStatus::HEALTHY);

  // The operator's reset: a new estimator. The reset is answered at once and the status keeps
  // coming, on the ROS clock, while it is brought up.
  std::vector<double> arrivals;
  auto watch = rover.harness.node().create_subscription<LocalizationStatus>(
    "localization/status", 100, [&](const LocalizationStatus & m) {
      if (m.state == LocalizationStatus::REBUILDING) {
        arrivals.push_back(rclcpp::Time(m.header.stamp).seconds());
      }
    });
  auto client = rover.harness.node().create_client<std_srvs::srv::Trigger>("localization/reset");
  ASSERT_TRUE(rover.harness.spin_until([&] {return client->service_is_ready();}, 5s));
  auto answer = client->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  ASSERT_TRUE(
    rover.harness.spin_until(
      [&] {return answer.wait_for(0s) == std::future_status::ready;}, 1s));
  EXPECT_TRUE(answer.get()->success);
  ASSERT_TRUE(
    rover.run_clock_until(
      [&] {return rover.status->last().state == LocalizationStatus::REBUILDING;}, 2s));
  // The new estimator is up when the supervisor stops waiting for it; then its topics connect.
  ASSERT_TRUE(
    rover.run_clock_until(
      [&] {return rover.status->last().reason != "starting_estimator";}, 5s));
  ASSERT_TRUE(rover.connected());
  rover.lio->clear();
  ASSERT_TRUE(rover.drive(1e9));
  print(rover.status->messages());
  ASSERT_GT(arrivals.size(), 10u);
  for (size_t i = 1; i < arrivals.size(); ++i) {
    EXPECT_LT(arrivals[i] - arrivals[i - 1], 0.2) << i;
  }
  EXPECT_EQ(rover.status->last().state, LocalizationStatus::HEALTHY);
  EXPECT_TRUE(rover.status->last().motion_permitted);
  EXPECT_EQ(rover.status->last().epoch, 2u);
  EXPECT_EQ(rover.lio->last().epoch, 1u);   // a new estimator, not a restart of the old one
  for (const auto & m : rover.status->messages()) {
    EXPECT_NE(m.state, LocalizationStatus::FAULTED);
  }

  // The estimator ends with its supervisor: nothing is left publishing.
  EXPECT_EQ(rover.harness.node().count_publishers("lio/status"), 1u);
  rover.harness.remove(rover.node);
  rover.node.reset();
  EXPECT_TRUE(
    rover.harness.spin_until(
      [&] {return rover.harness.node().count_publishers("lio/status") == 0;}, 5s));
  EXPECT_EQ(rover.harness.node().count_publishers("localization/status"), 0u);
}
