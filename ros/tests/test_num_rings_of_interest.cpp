#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <vector>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "GroundSegmentationServer.hpp"
#include "Utils.hpp"

using sensor_msgs::msg::PointCloud2;

namespace {

constexpr double kSectorAngle = 2 * M_PI / 16;  // one sector of the first zone

// Strip from 3.0 m to 3.3 m around the blind spot: level floor 1.7 m below the sensor, or, in the
// first sector only, a 20 degree slope that starts inside the blind spot. `rough` is in metres.
void AddStrip(std::vector<Eigen::Vector3d> &points, int sector, bool slope, double rough) {
  for (int i = 0; i < 40; ++i) {
    for (int j = 0; j < 7; ++j) {
      const double r     = 3.0 + 0.05 * j;
      const double angle = (sector + (i + 0.5) / 40) * kSectorAngle;
      const double rise  = slope ? (r - 2.0) * std::tan(20 * M_PI / 180) : 0.0;
      const double noise = (i + j) % 2 ? rough : -rough;
      points.emplace_back(r * std::cos(angle), r * std::sin(angle), -1.7 + rise + noise);
    }
  }
}

std::vector<Eigen::Vector3d> Scan(bool with_slope) {
  std::vector<Eigen::Vector3d> points;
  AddStrip(points, 0, with_slope, with_slope ? 0.03 : 0.005);
  for (int sector = 1; sector < 16; ++sector) AddStrip(points, sector, false, 0.005);
  return points;
}

struct Counts {
  int slope = 0;
  int level = 0;
};

class NumRingsOfInterest : public ::testing::Test {
 protected:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }

  // Runs the node on a level scan and then on the scan with the slope, and returns the number of
  // ground points it publishes for the second scan.
  std::optional<Counts> GroundPoints(std::optional<int> num_rings) {
    rclcpp::NodeOptions options;
    if (num_rings) options.append_parameter_override("num_rings_of_interest", *num_rings);
    auto server = std::make_shared<patchworkpp_ros::GroundSegmentationServer>(options);
    auto tester = std::make_shared<rclcpp::Node>("tester");

    PointCloud2::ConstSharedPtr ground;
    auto input        = tester->create_publisher<PointCloud2>("pointcloud_topic", 10);
    auto subscription = tester->create_subscription<PointCloud2>(
        "/patchworkpp/ground", 10, [&](PointCloud2::ConstSharedPtr msg) { ground = msg; });

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(server);
    executor.add_node(tester);
    const auto wait_for = [&](const auto &done, std::chrono::seconds limit) {
      const auto end = std::chrono::steady_clock::now() + limit;
      while (!done() && std::chrono::steady_clock::now() < end) {
        executor.spin_once(std::chrono::milliseconds(20));
      }
      return done();
    };

    const auto connected = [&] {
      return input->get_subscription_count() > 0 && subscription->get_publisher_count() > 0;
    };
    if (!wait_for(connected, std::chrono::seconds(20))) return {};

    for (const bool with_slope : {false, true}) {
      std_msgs::msg::Header header;
      header.frame_id       = "lidar";
      header.stamp.sec      = with_slope ? 2 : 1;
      const auto scan       = patchworkpp_ros::utils::EigenToPointCloud2(Scan(with_slope), header);
      const auto is_replied = [&] { return ground && ground->header.stamp == header.stamp; };
      // The node subscribes with best effort, so a scan may get lost: send it again.
      for (int attempt = 0; attempt < 10 && !is_replied(); ++attempt) {
        input->publish(*scan);
        wait_for(is_replied, std::chrono::seconds(2));
      }
      if (!is_replied()) return {};
    }

    Counts counts;
    for (const auto &p : patchworkpp_ros::utils::PointCloud2ToEigen(ground)) {
      const double angle = std::atan2(p.y(), p.x());
      ++(angle > 0 && angle < kSectorAngle ? counts.slope : counts.level);
    }
    return counts;
  }
};

constexpr int kPointsPerStrip = 40 * 7;

TEST_F(NumRingsOfInterest, FourRingsRejectTheSlope) {
  const auto counts = GroundPoints(4);
  ASSERT_TRUE(counts) << "no answer from the node";
  EXPECT_EQ(counts->slope, 0);
  EXPECT_EQ(counts->level, 15 * kPointsPerStrip);
}

TEST_F(NumRingsOfInterest, DefaultRejectsTheSlopeToo) {
  const auto counts = GroundPoints({});
  ASSERT_TRUE(counts) << "no answer from the node";
  EXPECT_EQ(counts->slope, 0);
  EXPECT_EQ(counts->level, 15 * kPointsPerStrip);
}

TEST_F(NumRingsOfInterest, ZeroRingsKeepTheSlopeAsGround) {
  const auto counts = GroundPoints(0);
  ASSERT_TRUE(counts) << "no answer from the node";
  EXPECT_EQ(counts->slope, kPointsPerStrip);
  EXPECT_EQ(counts->level, 15 * kPointsPerStrip);
}

}  // namespace
