#pragma once
#include <Eigen/Geometry>
#include <array>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace ve {
using Vec = Eigen::Vector3d;
using Quat = Eigen::Quaterniond;
using Time = std::chrono::nanoseconds;
using Path = std::filesystem::path;
constexpr double deg = 3.14159265358979323846 / 180.0;
inline double seconds(Time t) {
    return std::chrono::duration<double>(t).count();
}

struct Pose {
    Vec p = Vec::Zero();
    Quat q = Quat::Identity(); // local to parent
    Pose operator*(const Pose& child) const { return {p + q * child.p, q * child.q}; }
    Vec point(const Vec& local) const { return p + q * local; }
    Vec local(const Vec& point) const { return q.conjugate() * (point - p); }
    static Pose fromDegrees(Vec xyz, Vec rollPitchYaw);
    Vec degrees() const;
};
struct Twist {
    Vec linear = Vec::Zero(), angular = Vec::Zero(); // body axes, m/s and rad/s
};
struct RosTopics {
    std::string cmd_vel_topic = "/cmd_vel";
    std::string lidar_topic = "/lidar/points";
    std::string imu_topic = "/imu/data_raw";
    std::string lidar_frame_id = "lidar_link";
    std::string imu_frame_id = "imu_link";
};
struct Config {
    Path scene;
    RosTopics ros2;
    Pose initial, lidar_mount, imu_mount;
    Twist command;
    int imu_hz = 200, scan_hz = 10, columns = 1800, workers = 8;
    std::vector<double> elevation_deg;
    double min_range = 0.2, max_range = 100, range_sigma = 0;
    double accel_sigma = 0, gyro_sigma = 0;
    Vec accel_bias = Vec::Zero(), gyro_bias = Vec::Zero();
    Vec gravity{0, 0, -9.81};
    double max_accel = 0, max_alpha = 0; // 0 = direct
    bool rolling = true;
    uint32_t seed = 42;
    static Config load(const Path& file);
    void validate() const;
};

struct Surface {
    std::string name;
    Vec color;
    float reflectivity;
    std::vector<Vec> vertices;
    std::vector<std::array<unsigned, 3>> faces;
};
struct Hit {
    double range;
    int object;
};
class Scene {
public:
    explicit Scene(const Path& path);
    const std::vector<Surface>& surfaces() const;
    Vec lower() const;
    Vec upper() const;
    // Unit direction. object == -1 if the ray misses.
    Hit cast(const Vec& origin, const Vec& direction, double limit) const;

private:
    struct Impl;
    std::shared_ptr<const Impl> data_;
};

struct Imu {
    Time stamp;
    Vec acceleration, angular_velocity; // specific force and gyro, IMU axes
    Pose truth;
    Twist velocity;
};
struct Point {
    Eigen::Vector3f raw, deskewed, world;
    float range, intensity;
    uint32_t offset_ns;
    uint16_t ring, column;
    int object_id;
};
struct Scan {
    Time start, end;
    Pose reference; // world_from_lidar at start
    std::vector<Pose> columns;
    std::vector<Point> points;
    double compute_ms = 0;
};
using Cloud = std::shared_ptr<const Scan>;
struct Samples {
    std::vector<Imu> imu;
    std::vector<Cloud> scans;
};
class Simulator {
public:
    explicit Simulator(Config cfg);
    ~Simulator();
    Simulator(const Simulator&) = delete;
    Simulator& operator=(const Simulator&) = delete;
    const Config& config() const;
    const Scene& scene() const;
    Time time() const;
    Pose pose() const;
    Twist velocity() const;
    void reset(Pose pose);
    void setVelocity(Twist cmd);
    Samples step(Time dt);
    Cloud scanAt(Pose body) const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
void writeCloud(const Scan&, const Path& file);
class Recorder {
public:
    explicit Recorder(const Path& dir);
    ~Recorder();
    void write(const Samples&);

private:
    struct Impl;
    std::unique_ptr<Impl> data_;
};
} // namespace ve
