#include "ros_bridge.hpp"
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <bit>
#include <cstring>
#include <utility>

namespace ve {
namespace {
using VelocityMsg = geometry_msgs::msg::Twist;
using ImuMsg = sensor_msgs::msg::Imu;
using CloudMsg = sensor_msgs::msg::PointCloud2;
using Field = sensor_msgs::msg::PointField;

CloudMsg cloudMessage(const Scan& scan, const RosTopics& topics, int64_t epoch) {
    CloudMsg msg;
    msg.header.stamp = rclcpp::Time(epoch + scan.start.count());
    msg.header.frame_id = topics.lidar_frame_id;
    msg.height = 1;
    msg.width = static_cast<uint32_t>(scan.points.size());
    msg.is_dense = true;
    msg.is_bigendian = (std::endian::native == std::endian::big);
    auto field = [&](const char* name, uint32_t offset, uint8_t type) {
        auto& f = msg.fields.emplace_back();
        f.name = name;
        f.offset = offset;
        f.datatype = type;
        f.count = 1;
    };
    field("x", 0, Field::FLOAT32);
    field("y", 4, Field::FLOAT32);
    field("z", 8, Field::FLOAT32);
    field("intensity", 12, Field::FLOAT32);
    field("ring", 16, Field::UINT16);
    field("column", 18, Field::UINT16);
    field("time", 20, Field::FLOAT32);
    field("offset_ns", 24, Field::UINT32);
    msg.point_step = 28;
    msg.row_step = msg.width * msg.point_step;
    msg.data.resize(msg.row_step);
    auto* dst = msg.data.data();
    for (const auto& p : scan.points) {
        // Raw sensor-frame coordinates at acquisition; time is relative to scan start.
        std::memcpy(dst, p.raw.data(), 12);
        std::memcpy(dst + 12, &p.intensity, 4);
        std::memcpy(dst + 16, &p.ring, 2);
        std::memcpy(dst + 18, &p.column, 2);
        const float seconds = p.offset_ns * 1e-9f;
        std::memcpy(dst + 20, &seconds, 4);
        std::memcpy(dst + 24, &p.offset_ns, 4);
        dst += msg.point_step;
    }
    return msg;
}
struct RosSession {
    RosSession() { rclcpp::init(0, nullptr); }
    ~RosSession() {
        if (rclcpp::ok())
            rclcpp::shutdown();
    }
};
class Bridge final : public TopicBridge {
    RosSession session;
    rclcpp::Node::SharedPtr node;
    rclcpp::executors::SingleThreadedExecutor executor;
    rclcpp::Subscription<VelocityMsg>::SharedPtr velocity;
    rclcpp::Publisher<ImuMsg>::SharedPtr imu;
    rclcpp::Publisher<CloudMsg>::SharedPtr lidar;
    std::optional<Twist> pending;
    RosTopics topics;
    ImuMsg imu_msg;
    int64_t epoch = 0;

public:
    explicit Bridge(const Config& c)
        : node(std::make_shared<rclcpp::Node>("virtual_env")), topics(c.ros2) {
        velocity = node->create_subscription<VelocityMsg>(
            topics.cmd_vel_topic, rclcpp::QoS(1).best_effort(), [this](const VelocityMsg& msg) {
                Twist cmd{{msg.linear.x, msg.linear.y, msg.linear.z},
                          {msg.angular.x, msg.angular.y, msg.angular.z}};
                if (cmd.linear.allFinite() && cmd.angular.allFinite())
                    pending = cmd;
                else
                    RCLCPP_WARN(node->get_logger(), "Ignoring non-finite velocity");
            });
        lidar = node->create_publisher<CloudMsg>(topics.lidar_topic, rclcpp::QoS(3).reliable());
        imu = node->create_publisher<ImuMsg>(topics.imu_topic, rclcpp::QoS(100).reliable());
        imu_msg.header.frame_id = topics.imu_frame_id;
        imu_msg.orientation_covariance[0] = -1.;
        for (int i : {0, 4, 8}) {
            imu_msg.linear_acceleration_covariance[i] = c.accel_sigma * c.accel_sigma;
            imu_msg.angular_velocity_covariance[i] = c.gyro_sigma * c.gyro_sigma;
        }
        executor.add_node(node);
        reset();
        RCLCPP_INFO(node->get_logger(), "Twist IN %s | PointCloud2 OUT %s | Imu OUT %s",
                    velocity->get_topic_name(), lidar->get_topic_name(), imu->get_topic_name());
    }
    bool ok() const override { return rclcpp::ok(); }
    void reset() override {
        epoch = node->now().nanoseconds();
        pending.reset();
    }
    std::optional<Twist> poll() override {
        executor.spin_some();
        return std::exchange(pending, std::nullopt);
    }
    void publish(const Samples& samples) override {
        // Publish every sample, even when the display can only show the latest one.
        for (const auto& m : samples.imu) {
            imu_msg.header.stamp = rclcpp::Time(epoch + m.stamp.count());
            imu_msg.angular_velocity.x = m.angular_velocity.x();
            imu_msg.angular_velocity.y = m.angular_velocity.y();
            imu_msg.angular_velocity.z = m.angular_velocity.z();
            imu_msg.linear_acceleration.x = m.acceleration.x();
            imu_msg.linear_acceleration.y = m.acceleration.y();
            imu_msg.linear_acceleration.z = m.acceleration.z();
            imu->publish(imu_msg);
        }
        for (const auto& scan : samples.scans)
            lidar->publish(cloudMessage(*scan, topics, epoch));
    }
};
} // namespace
std::unique_ptr<TopicBridge> connectRos(const Config& c) {
    return std::make_unique<Bridge>(c);
}
} // namespace ve
