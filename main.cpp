#include <virtual_env/simulator.hpp>
#include "src/ros_bridge.hpp"
#include <thread>
#ifdef VE_GUI
#include "src/gui.hpp"
#endif
#include <algorithm>
#include <iostream>
#include <iomanip>
#include <numeric>
#include <optional>

using namespace std::chrono_literals;
namespace {
using namespace ve;
struct Options {
    Path config = VE_DEFAULT_CONFIG, scene, out, map, view, ui_check;
    bool headless = false, instant = false, flat = false;
    bool ros2 = false, timed = false;
    double duration = 1;
    std::optional<Pose> pose;
    std::optional<Twist> cmd;
};
void usage() {
    std::cout << R"(VirtualEnv | 6-DoF kinematic LiDAR / IMU simulator
  virtual_env                          Qt + VTK viewer
  --ros2                               live Twist / PointCloud2 / Imu (see ros2 in YAML)
  --map-only                           Qt top view without OpenGL
  --config FILE                        YAML simulator settings
  --scene FILE                         override scene YAML
  --pose x y z roll pitch yaw          metres and degrees (ZYX)
  --velocity vx vy vz wx wy wz         body m/s and rad/s
  --headless [--duration SEC]          offline 1 s, or continuous with --ros2
  --scan                               single instantaneous scan at initial pose
  --out NEW_DIR                        CSV + binary PCD, headless only
  --view-png FILE                      render 3-D view via EGL after offline run
  --map-png FILE                       render a top view after offline run
)";
}
Options parse(int argc, char** argv) {
    Options o;
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        auto value = [&]() -> std::string {
            if (++i >= argc)
                throw std::invalid_argument("Missing argument after " + arg);
            return argv[i];
        };
        auto number = [&]() {
            auto s = value();
            size_t end;
            auto v = std::stod(s, &end);
            if (end != s.size() || !std::isfinite(v))
                throw std::invalid_argument("Invalid number " + s);
            return v;
        };
        auto vector = [&]() -> Vec { return {number(), number(), number()}; };
        if (arg == "--ros2")
            o.ros2 = true;
        else if (arg == "--config")
            o.config = value();
        else if (arg == "--scene")
            o.scene = value();
        else if (arg == "--out") {
            o.out = value();
            o.headless = true;
        } else if (arg == "--view-png") {
            o.view = value();
            o.headless = true;
        } else if (arg == "--map-png") {
            o.map = value();
            o.headless = true;
        } else if (arg == "--map-only")
            o.flat = true;
        else if (arg == "--ui-check") {
            o.ui_check = value();
            o.flat = true;
        } else if (arg == "--headless")
            o.headless = true;
        else if (arg == "--scan") {
            o.instant = true;
            o.headless = true;
        } else if (arg == "--duration") {
            o.timed = true;
            o.duration = number();
            o.headless = true;
        } else if (arg == "--pose") {
            Vec xyz = vector();
            o.pose = Pose::fromDegrees(xyz, vector());
        } else if (arg == "--velocity")
            o.cmd = Twist{vector(), vector()};
        else if (arg == "--help" || arg == "-h") {
            usage();
            std::exit(0);
        } else
            throw std::invalid_argument("Unknown argument " + arg);
    }
    if (o.duration <= 0 || o.duration > 86400)
        throw std::invalid_argument("Expected duration in (0,86400] seconds");
    return o;
}
int headless(const Config& c, const Options& opt, TopicBridge* bridge) {
    Simulator sim(c);
    std::unique_ptr<Recorder> rec;
    if (!opt.out.empty())
        rec = std::make_unique<Recorder>(opt.out);
    size_t numImu = 0, numScans = 0, numHits = 0;
    std::vector<double> elapsed;
    auto end = Time(std::llround(opt.duration * 1e9));
    const bool continuous =
        bridge && !opt.timed && !opt.instant && opt.out.empty() && opt.map.empty() && opt.view.empty();
    if (bridge)
        bridge->reset();
    auto start = std::chrono::steady_clock::now();
    Cloud cloud;
#ifdef VE_GUI
    Frame frame;
    frame.trail.push_back(sim.pose().p);
#endif
    do {
        if (bridge) {
            if (!bridge->ok())
                break;
            if (auto cmd = bridge->poll())
                sim.setVelocity(*cmd);
        }
        Samples data;
        if (opt.instant)
            data.scans.push_back(sim.scanAt(sim.pose()));
        else
            data = sim.step(continuous ? 5ms : std::min(Time(bridge ? 5ms : 10ms), end - sim.time()));
        if (bridge) {
            if (!opt.instant)
                std::this_thread::sleep_until(start + sim.time());
            if (bridge->ok())
                bridge->publish(data);
        }
        if (rec && (!data.imu.empty() || !data.scans.empty()))
            rec->write(data);
        numImu += data.imu.size();
        numScans += data.scans.size();
        for (const auto& s : data.scans) {
            cloud = s;
            numHits += s->points.size();
            if (!continuous)
                elapsed.push_back(s->compute_ms);
        }
#ifdef VE_GUI
        if (!opt.map.empty() || !opt.view.empty()) {
            if (!data.imu.empty())
                frame.imu = data.imu.back();
            if ((sim.pose().p - frame.trail.back()).norm() > .025)
                frame.trail.push_back(sim.pose().p);
        }
#endif
    } while (!opt.instant && (continuous || sim.time() < end));
    double real = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    std::cout << std::fixed << std::setprecision(6) << "sim_s=" << seconds(sim.time())
              << " imu=" << numImu << " scans=" << numScans << " hits=" << numHits << " wall_s=" << real
              << "\nxyz=" << sim.pose().p.transpose() << " rpy_deg=" << sim.pose().degrees().transpose()
              << '\n';
    if (!elapsed.empty()) {
        std::sort(elapsed.begin(), elapsed.end());
        std::cout << "scan_mean_ms="
                  << std::accumulate(elapsed.begin(), elapsed.end(), 0.) / elapsed.size()
                  << " scan_p95_ms=" << elapsed[static_cast<size_t>(std::ceil(.95 * elapsed.size())) - 1]
                  << '\n';
    }
#ifdef VE_GUI
    if (!opt.map.empty() || !opt.view.empty()) {
        frame.body = sim.pose();
        frame.time = sim.time();
        frame.velocity = sim.velocity();
        frame.cloud = cloud;
        if (!opt.map.empty())
            saveMap(opt.map, sim.scene(), c, frame);
        if (!opt.view.empty())
            View3D::save(opt.view, sim.scene(), c, frame);
    }
#endif
    return 0;
}
} // namespace
int main(int argc, char** argv) try {
    auto opt = parse(argc, argv);
    auto cfg = ve::Config::load(opt.config);
    if (!opt.scene.empty())
        cfg.scene = std::filesystem::absolute(opt.scene);
    if (opt.pose)
        cfg.initial = *opt.pose;
    if (opt.cmd)
        cfg.command = *opt.cmd;
    cfg.validate();
    std::unique_ptr<ve::TopicBridge> bridge;
    if (opt.ros2) {
#ifdef VE_ROS2
        bridge = ve::connectRos(cfg);
#else
        throw std::runtime_error("ROS 2 support is off in this build. Use ./run.sh --ros2");
#endif
    }
#ifdef VE_GUI
    if (!opt.headless)
        return ve::desktop(argc, argv, cfg, opt.flat, opt.ui_check, bridge.get());
#else
    if (!opt.map.empty() || !opt.view.empty() || !opt.headless)
        throw std::runtime_error("Built without GUI. Use --headless or configure -DVE_GUI=ON.");
#endif
    return headless(cfg, opt, bridge.get());
} catch (const std::exception& e) {
    std::cerr << "VirtualEnv: " << e.what() << "\n";
    return 1;
}
