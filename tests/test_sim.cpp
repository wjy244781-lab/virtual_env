#include <virtual_env/simulator.hpp>
#include <gtest/gtest.h>
#include <fstream>
#include <random>
#include <numbers>

using namespace ve;
using namespace std::chrono_literals;
namespace {
const Path root = VE_ROOT;
Config room() {
    auto c = Config::load(root / "configs/simulator.yaml");
    c.scene = root / "scenes/room.yaml";
    c.initial = {{0, 0, 1}, Quat::Identity()};
    c.lidar_mount = {};
    c.columns = 4;
    c.elevation_deg.assign(1, 0.);
    c.rolling = true;
    return c;
}
struct TempDir {
    Path dir =
        std::filesystem::temp_directory_path() / ("ve_test_" + std::to_string(std::random_device{}()));
    TempDir() { std::filesystem::create_directory(dir); }
    ~TempDir() { std::filesystem::remove_all(dir); }
};
TEST(Geometry, AxialAndParallelRays) {
    Scene scene(room().scene);
    EXPECT_NEAR(scene.cast({0, 0, 1}, {1, 0, 0}, 10).range, 5, 1e-10);
    EXPECT_NEAR(scene.cast({0, 0, 1}, {0, 0, -1}, 10).range, 1, 1e-10);
    EXPECT_NEAR(scene.cast({0, 0, 1}, {0, 0, 1}, 10).range, 2, 1e-10);
    EXPECT_NEAR(scene.cast({0, 0, 1}, Vec(1, 1, 0).normalized(), 10).range, 5 * std::sqrt(2.), 1e-10);
    EXPECT_EQ(scene.cast({0, 0, 1}, {1, 0, 0}, 4.999).object, -1);
    EXPECT_NEAR(scene.cast({1, 0, 1}, {1, 0, 0}, 10).range, 4, 1e-10);
}
TEST(Geometry, NearestBeforeMinRange) {
    auto c = room();
    c.initial.p.x() = 4.9;
    Simulator s(c);
    auto scan = s.scanAt(c.initial);
    ASSERT_EQ(scan->points.size(), 3u);
    for (auto& p : scan->points)
        EXPECT_NE(p.column, 0);
}
TEST(Geometry, ImportedAndRotatedOccluder) {
    TempDir tmp;
    std::ofstream(tmp.dir / "wall.obj") << "v -1 -1 0\nv 1 -1 0\nv 0 1 0\nf 1 2 3\n";
    std::ofstream(tmp.dir / "test.yaml")
        << "objects:\n"
           "  - {name: back, type: box, xyz: [4,0,1], size: [1,2,2]}\n"
           "  - {name: model, type: mesh, file: wall.obj, xyz: [2,0,1], rpy_deg: [0,90,0]}\n";
    Scene scene(tmp.dir / "test.yaml");
    Hit hit = scene.cast({0, 0, 1}, Vec::UnitX(), 10);
    EXPECT_EQ(hit.object, 1);
    EXPECT_NEAR(hit.range, 2, 1e-9);
    EXPECT_EQ(scene.cast({0, 0, 1}, -Vec::UnitX(), 10).object, -1);
}
TEST(Geometry, WarehouseAisles) {
    Scene scene(root / "scenes/warehouse.yaml");
    // Validate the inner wall faces and clear lanes at vehicle height, not just scene bounds.
    for (double sign : {-1., 1.}) {
        for (double y : {-2.49, 0., 2.49})
            EXPECT_NEAR(scene.cast({0, y, 0.91}, {sign, 0, 0}, 40).range, 16, 1e-8);
        for (double x : {-1.99, 0., 1.99})
            EXPECT_NEAR(scene.cast({x, 0, 0.91}, {0, sign, 0}, 40).range, 10, 1e-8);
        EXPECT_NEAR(scene.cast({15 * sign, 9, 1}, -Vec::UnitZ(), 10).range, 1, 1e-8);
    }
    const auto hit = scene.cast({0, -4, 1}, Vec::UnitX(), 10);
    EXPECT_EQ(scene.surfaces().at(hit.object).name, "post3");
    EXPECT_NEAR(hit.range, 4.85, 1e-8);
}
TEST(Geometry, Cylinder) {
    Scene scene(root / "scenes/warehouse_compact.yaml");
    auto hit = scene.cast({0, -.36, 1}, Vec::UnitX(), 10);
    EXPECT_EQ(scene.surfaces().at(hit.object).name, "post3");
    EXPECT_NEAR(hit.range, 1.99, 1e-8);
}
TEST(Geometry, ExtrinsicsAndInstantScan) {
    auto c = room();
    c.initial = Pose::fromDegrees({1, 0, 1}, {0, 0, 90});
    c.lidar_mount = Pose::fromDegrees({1, 0, 0}, {0, 0, -90});
    Simulator sim(c);
    auto scan = sim.scanAt(c.initial);
    ASSERT_EQ(scan->points.size(), 4u);
    EXPECT_NEAR(scan->points[0].range, 4, 1e-6);
    EXPECT_TRUE(scan->points[0].world.isApprox(Eigen::Vector3f(5, 1, 1)));
    for (auto& point : scan->points) {
        EXPECT_EQ(point.offset_ns, 0u);
        EXPECT_TRUE(point.raw.isApprox(point.deskewed, 1e-6f));
    }
    EXPECT_EQ(sim.time(), 0ns);
}
TEST(Motion, ConstantBodyTwistArc) {
    Simulator sim(room());
    sim.setVelocity({{1, 0, 0}, {0, 0, std::numbers::pi / 2}});
    auto sample = sim.step(1s);
    double r = 2 / std::numbers::pi;
    EXPECT_TRUE(sim.pose().p.isApprox(Vec(r, r, 1), 1e-10));
    EXPECT_NEAR(sim.pose().degrees().z(), 90, 1e-9);
    EXPECT_NEAR(sample.imu.back().acceleration.y(), std::numbers::pi / 2, 1e-9);
    EXPECT_NEAR(sample.imu.back().angular_velocity.z(), std::numbers::pi / 2, 1e-9);
}
TEST(Motion, SmoothAccelerationAndReset) {
    auto c = room();
    c.max_accel = 2;
    c.max_alpha = 1;
    Simulator sim(c);
    sim.setVelocity({{3, 0, 0}, {0, 0, 0}});
    auto d = sim.step(500ms);
    EXPECT_NEAR(sim.velocity().linear.x(), 1, 1e-9);
    EXPECT_NEAR(sim.pose().p.x(), .25, 1e-9);
    EXPECT_NEAR(d.imu.back().acceleration.x(), 2, 1e-9);
    sim.reset(c.initial);
    EXPECT_EQ(sim.time(), 0ns);
    EXPECT_TRUE(sim.step(5ms).imu[0].acceleration.isApprox(Vec(0, 0, 9.81)));
}
TEST(IMU, TiltVelocityAndGravity) {
    auto c = room();
    c.initial = Pose::fromDegrees({0, 0, 1}, {90, 0, 0});
    Simulator sim(c);
    auto s = sim.step(5ms).imu.at(0);
    EXPECT_TRUE(s.acceleration.isApprox(Vec(0, 9.81, 0), 1e-10));
    EXPECT_EQ(s.angular_velocity.norm(), 0);
    sim.setVelocity({{0, 1, 0}, Vec::Zero()});
    auto d = sim.step(10ms);
    EXPECT_NEAR(sim.pose().p.z(), 1.01, 1e-9);
    EXPECT_NEAR(d.imu[0].acceleration.y(), 209.81, 1e-8);
    EXPECT_TRUE(d.imu[1].acceleration.isApprox(Vec(0, 9.81, 0), 1e-9));
}
TEST(IMU, LeverArmAndMount) {
    auto c = room();
    c.imu_mount = Pose::fromDegrees({1, 0, 0}, {0, 0, 90});
    Simulator sim(c);
    sim.setVelocity({Vec::Zero(), {0, 0, 2}});
    auto imu = sim.step(20ms).imu.back();
    EXPECT_TRUE(imu.acceleration.isApprox(Vec(0, 4, 9.81), 1e-9));
}
TEST(Schedule, CountsAndClock) {
    Simulator sim(room());
    auto s = sim.step(10s);
    ASSERT_EQ(s.imu.size(), 2000u);
    ASSERT_EQ(s.scans.size(), 100u);
    EXPECT_EQ(s.imu.back().stamp, 10s);
    EXPECT_EQ(s.scans.back()->end, 10s);
    EXPECT_EQ(s.scans.front()->start, 0ns);
    EXPECT_EQ(s.imu.front().stamp, 5ms);
    EXPECT_TRUE(sim.step(0ns).imu.empty());
    EXPECT_THROW(sim.step(-1ns), std::invalid_argument);
}
TEST(Schedule, NonIntegralPeriodsAndIrregularSteps) {
    auto c = room();
    c.scan_hz = 30;
    c.imu_hz = 333;
    Simulator sim(c);
    size_t scans = 0, imus = 0;
    for (int i = 0; i < 100; ++i) {
        auto d = sim.step(13ms);
        scans += d.scans.size();
        imus += d.imu.size();
    }
    EXPECT_EQ(sim.time(), 1300ms);
    EXPECT_EQ(scans, 39u);
    EXPECT_EQ(imus, 432u);
}
TEST(Lidar, DistortionAndDeskew) {
    Simulator sim(room());
    sim.setVelocity({{1, 0, 0}, Vec::Zero()});
    sim.step(25ms);
    sim.setVelocity({{2, 0, 0}, Vec::Zero()});
    auto cloud = sim.step(75ms).scans.at(0);
    ASSERT_EQ(cloud->points.size(), 4u);
    const auto& p = cloud->points[2];
    EXPECT_EQ(p.offset_ns, 50000000u);
    EXPECT_NEAR(p.range, 5.075, 1e-6);
    EXPECT_NEAR(p.raw.x(), -5.075, 1e-6);
    EXPECT_NEAR(p.world.x(), -5, 1e-6);
    EXPECT_NEAR(p.deskewed.x(), -5, 1e-6);
    EXPECT_NEAR(cloud->columns[2].p.x(), .075, 1e-9);
}
TEST(Lidar, PoseConsistencyDuringRotation) {
    auto c = room();
    c.columns = 32;
    c.lidar_mount = Pose::fromDegrees({.2, .1, .3}, {3, 4, 5});
    Simulator sim(c);
    sim.setVelocity({{.7, .1, .2}, {.4, -.3, 1}});
    auto frame = sim.step(100ms).scans.at(0);
    ASSERT_EQ(frame->points.size(), 32u);
    for (auto& p : frame->points) {
        Vec w = frame->columns[p.column].point(p.raw.cast<double>());
        EXPECT_LT((w - p.world.cast<double>()).norm(), 1e-6);
        EXPECT_LT((w - frame->reference.point(p.deskewed.cast<double>())).norm(), 1e-6);
    }
}
TEST(Lidar, DeterministicNoise) {
    auto c = room();
    c.columns = 2500;
    c.accel_sigma = .01;
    c.range_sigma = .1;
    Simulator a(c);
    c.workers = 1;
    Simulator b(c);
    auto x = a.step(100ms), y = b.step(100ms);
    EXPECT_EQ(x.imu[2].acceleration, y.imu[2].acceleration);
    const auto& v = x.scans[0]->points;
    const auto& w = y.scans[0]->points;
    ASSERT_EQ(v.size(), w.size());
    EXPECT_NE(v[0].range, 5);
    for (size_t i = 0; i < w.size(); ++i)
        EXPECT_EQ(v[i].range, w[i].range);
}
TEST(Data, ExportPCDMetadataAndSize) {
    TempDir tmp;
    Simulator s(room());
    auto data = s.step(100ms);
    {
        Recorder recorder(tmp.dir);
        recorder.write(data);
    }
    std::ifstream pcd(tmp.dir / "cloud_0.pcd", std::ios::binary);
    std::string line;
    while (std::getline(pcd, line) && line != "DATA binary") {
    }
    ASSERT_TRUE(pcd.good());
    auto start = pcd.tellg();
    pcd.seekg(0, std::ios::end);
    EXPECT_EQ(pcd.tellg() - start, 4 * 56);
    EXPECT_THROW({ Recorder again(tmp.dir); }, std::runtime_error);
}
TEST(Config, RosTopicMapping) {
    TempDir tmp;
    const auto yaml = tmp.dir / "cfg.yaml";
    const auto write = [&](const char* ros) {
        std::ofstream(yaml)
            << "scene: room.yaml\nlidar: {hz: 10, columns: 90, angles_deg: [0], range_m: [0, 50]}\n"
               "imu: {hz: 200}\n"
            << ros;
    };
    write("");
    const auto defaults = Config::load(yaml);
    EXPECT_EQ(defaults.ros2.cmd_vel_topic, "/cmd_vel");
    EXPECT_EQ(defaults.ros2.lidar_topic, "/lidar/points");
    EXPECT_EQ(defaults.ros2.imu_topic, "/imu/data_raw");
    write("ros2: {cmd_vel_topic: /robot/v, lidar_topic: /robot/cloud, imu_topic: /robot/i, "
          "lidar_frame_id: laser, imu_frame_id: inertial}");
    const auto custom = Config::load(yaml);
    EXPECT_EQ(custom.ros2.cmd_vel_topic, "/robot/v");
    EXPECT_EQ(custom.ros2.lidar_topic, "/robot/cloud");
    EXPECT_EQ(custom.ros2.imu_topic, "/robot/i");
    EXPECT_EQ(custom.ros2.lidar_frame_id, "laser");
    EXPECT_EQ(custom.ros2.imu_frame_id, "inertial");
    write("ros2: {cmd_vel_topic: ''}");
    EXPECT_THROW(Config::load(yaml), std::invalid_argument);
    write("ros2: {lidar_topic: /same, imu_topic: /same}");
    EXPECT_THROW(Config::load(yaml), std::invalid_argument);
}
TEST(Config, InvalidSettings) {
    auto c = room();
    c.imu_hz = 0;
    EXPECT_THROW(c.validate(), std::invalid_argument);
    c = room();
    c.elevation_deg.assign(1, 99.);
    EXPECT_THROW(c.validate(), std::invalid_argument);
    c = room();
    c.columns = 0;
    EXPECT_THROW(c.validate(), std::invalid_argument);
    c = room();
    c.initial.q.coeffs().setZero();
    EXPECT_THROW(c.validate(), std::invalid_argument);
}
} // namespace
