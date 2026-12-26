#include "../src/ros_bridge.hpp"
#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <cstring>
#include <thread>

using namespace std::chrono_literals;
namespace {
TEST(ROS2, CustomTopicsRoundTrip) {
    auto c = ve::Config::load(ve::Path(VE_ROOT) / "configs/simulator.yaml");
    c.ros2 = {"/ve_test/velocity", "/ve_test/cloud", "/ve_test/imu", "test_laser", "test_imu"};
    c.columns = 32;
    c.elevation_deg.assign(1, 0.);
    c.imu_hz = 200;
    c.scan_hz = 10;
    c.rolling = true;
    auto bridge = ve::connectRos(c);
    auto peer = std::make_shared<rclcpp::Node>("ve_topic_test");
    using Cmd = geometry_msgs::msg::Twist;
    using Cloud = sensor_msgs::msg::PointCloud2;
    using Imu = sensor_msgs::msg::Imu;
    auto publisher = peer->create_publisher<Cmd>("/ve_test/velocity", 1);
    Cloud::SharedPtr cloud;
    std::vector<Imu> imu;
    auto clouds = peer->create_subscription<Cloud>("/ve_test/cloud", rclcpp::SensorDataQoS(),
                                                   [&](Cloud::SharedPtr m) { cloud = std::move(m); });
    auto imus = peer->create_subscription<Imu>("/ve_test/imu", rclcpp::QoS(100).reliable(),
                                               [&](const Imu& m) { imu.push_back(m); });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(peer);
    Cmd msg;
    msg.linear.x = 1.25;
    msg.angular.z = .4;
    std::optional<ve::Twist> received;
    for (int i = 0; i < 200 && !received; ++i) {
        executor.spin_some();
        if (clouds->get_publisher_count() && imus->get_publisher_count())
            publisher->publish(msg);
        std::this_thread::sleep_for(10ms);
        received = bridge->poll();
    }
    ASSERT_TRUE(received);
    EXPECT_DOUBLE_EQ(received->linear.x(), 1.25);
    EXPECT_DOUBLE_EQ(received->angular.z(), .4);
    ve::Simulator sim(c);
    sim.setVelocity(*received);
    auto samples = sim.step(100ms);
    EXPECT_GT((sim.pose().p - c.initial.p).norm(), .12);
    bridge->publish(samples);
    for (int i = 0; i < 200 && (!cloud || imu.size() < 20); ++i) {
        executor.spin_some();
        std::this_thread::sleep_for(5ms);
    }
    ASSERT_TRUE(cloud);
    ASSERT_EQ(imu.size(), 20u);
    ASSERT_EQ(cloud->header.frame_id, "test_laser");
    EXPECT_EQ(imu[0].header.frame_id, "test_imu");
    EXPECT_DOUBLE_EQ(imu.back().orientation_covariance[0], -1.);
    EXPECT_NEAR(imu.back().angular_velocity.z, .4, 1e-12);
    EXPECT_NEAR(imu.back().linear_acceleration.y, .5, 1e-10);
    EXPECT_NEAR(imu.back().linear_acceleration.z, 9.81, 1e-10);
    EXPECT_EQ((rclcpp::Time(imu[0].header.stamp) - rclcpp::Time(cloud->header.stamp)).nanoseconds(),
              5000000);
    EXPECT_EQ((rclcpp::Time(imu.back().header.stamp) - rclcpp::Time(cloud->header.stamp)).nanoseconds(),
              100000000);
    ASSERT_EQ(cloud->width, samples.scans[0]->points.size());
    ASSERT_GT(cloud->width, 1u);
    EXPECT_EQ(cloud->point_step, 28u);
    ASSERT_EQ(cloud->data.size(), cloud->width * 28);
    float x;
    uint32_t dt;
    std::memcpy(&x, cloud->data.data(), 4);
    std::memcpy(&dt, cloud->data.data() + 28 + 24, 4);
    EXPECT_FLOAT_EQ(x, samples.scans[0]->points[0].raw.x());
    EXPECT_EQ(dt, 3125000u);
}
} // namespace
