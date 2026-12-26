#include "parse.hpp"
#include <algorithm>

namespace ve {
Pose Pose::fromDegrees(Vec xyz, Vec rpy) {
    using A = Eigen::AngleAxisd;
    return {xyz, A(rpy.z() * deg, Vec::UnitZ()) * A(rpy.y() * deg, Vec::UnitY()) *
                     A(rpy.x() * deg, Vec::UnitX())};
}
Vec Pose::degrees() const {
    auto r = q.toRotationMatrix();
    double pitch = std::asin(std::clamp(-r(2, 0), -1., 1.));
    if (std::abs(r(2, 0)) > 1 - 1e-12)
        return Vec(0, pitch, std::atan2(-r(0, 1), r(1, 1))) / deg;
    return Vec(std::atan2(r(2, 1), r(2, 2)), pitch, std::atan2(r(1, 0), r(0, 0))) / deg;
}
Config Config::load(const Path& file) {
    auto root = YAML::LoadFile(file.string());
    Config cfg;
    cfg.scene = (std::filesystem::absolute(file).parent_path() / root["scene"].as<std::string>())
                    .lexically_normal();
    cfg.initial = parse::pose(root["initial"]);
    if (const auto ros = root["ros2"]) {
        if (!ros.IsMap())
            throw std::invalid_argument("ros2 must contain topic and frame names");
        auto read = [&](const char* name, std::string& value) {
            if (const auto item = ros[name]) {
                if (!item.IsScalar())
                    throw std::invalid_argument(std::string("Invalid ros2.") + name);
                value = item.as<std::string>();
            }
        };
        read("cmd_vel_topic", cfg.ros2.cmd_vel_topic);
        read("lidar_topic", cfg.ros2.lidar_topic);
        read("imu_topic", cfg.ros2.imu_topic);
        read("lidar_frame_id", cfg.ros2.lidar_frame_id);
        read("imu_frame_id", cfg.ros2.imu_frame_id);
    }
    const auto m = root["motion"], l = root["lidar"], i = root["imu"];
    if (m) {
        cfg.command = {parse::vec(m["linear"]), parse::vec(m["angular"])};
        cfg.max_accel = m["max_accel"].as<double>(0);
        cfg.max_alpha = m["max_alpha"].as<double>(0);
    }
    cfg.lidar_mount = parse::pose(l["mount"]);
    cfg.imu_mount = parse::pose(i["mount"]);
    cfg.imu_hz = i["hz"].as<int>();
    cfg.scan_hz = l["hz"].as<int>();
    cfg.columns = l["columns"].as<int>();
    cfg.workers = l["workers"].as<int>(8);
    if (l["angles_deg"])
        cfg.elevation_deg = l["angles_deg"].as<std::vector<double>>();
    else {
        const int n = l["channels"].as<int>();
        if (n < 1 || n > 1024)
            throw std::invalid_argument("channels must be 1..1024");
        const auto v = l["vertical_deg"].as<std::array<double, 2>>();
        for (int k = 0; k < n; ++k)
            cfg.elevation_deg.push_back(n == 1 ? (v[0] + v[1]) / 2 : v[0] + (v[1] - v[0]) * k / (n - 1));
    }
    auto range = l["range_m"].as<std::array<double, 2>>();
    cfg.min_range = range[0];
    cfg.max_range = range[1];
    cfg.rolling = l["rolling"].as<bool>(true);
    cfg.range_sigma = l["range_sigma"].as<double>(0);
    cfg.accel_sigma = i["accel_sigma"].as<double>(0);
    cfg.gyro_sigma = i["gyro_sigma"].as<double>(0);
    cfg.gravity = parse::vec(i["gravity"], cfg.gravity);
    cfg.accel_bias = parse::vec(i["accel_bias"]);
    cfg.gyro_bias = parse::vec(i["gyro_bias"]);
    cfg.seed = root["seed"].as<uint32_t>(42);
    cfg.validate();
    return cfg;
}
void Config::validate() const {
    for (const auto* name : {&ros2.cmd_vel_topic, &ros2.lidar_topic, &ros2.imu_topic,
                             &ros2.lidar_frame_id, &ros2.imu_frame_id}) {
        if (name->empty() || name->find_first_of(" \t\n\r") != std::string::npos)
            throw std::invalid_argument(
                "ROS 2 topic and frame names must be nonempty without whitespace");
    }
    if (ros2.cmd_vel_topic == ros2.lidar_topic || ros2.cmd_vel_topic == ros2.imu_topic ||
        ros2.lidar_topic == ros2.imu_topic)
        throw std::invalid_argument("Use distinct topics for cmd_vel, LiDAR and IMU");
    parse::checkPose(initial);
    parse::checkPose(lidar_mount);
    parse::checkPose(imu_mount);
    if (imu_hz < 1 || imu_hz > 10000 || scan_hz < 1 || scan_hz > 1000)
        throw std::invalid_argument("Expected 1..10000 Hz IMU and 1..1000 Hz lidar");
    if (workers < 1 || workers > 128 || columns < 1 || columns > 65535 || elevation_deg.empty() ||
        elevation_deg.size() > 1024 || columns * elevation_deg.size() > 4000000)
        throw std::invalid_argument("Invalid scan dimensions or worker count");
    for (double v : elevation_deg)
        if (!(std::abs(v) <= 90))
            throw std::invalid_argument("Invalid beam angle");
    for (double v : {min_range, max_range, max_accel, max_alpha, range_sigma, accel_sigma, gyro_sigma})
        if (!std::isfinite(v) || v < 0)
            throw std::invalid_argument("Expected finite nonnegative parameters");
    if (max_range <= min_range || !command.linear.allFinite() || !command.angular.allFinite() ||
        !gravity.allFinite() || !accel_bias.allFinite() || !gyro_bias.allFinite())
        throw std::invalid_argument("Invalid ranges, bias, gravity or velocity");
}
} // namespace ve
