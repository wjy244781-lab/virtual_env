#include <virtual_env/simulator.hpp>
#include <iostream>
using namespace std::chrono_literals;
int main(int argc, char** argv) {
    ve::Simulator sim(ve::Config::load(argc > 1 ? argv[1] : "configs/simulator.yaml"));
    sim.reset(ve::Pose::fromDegrees({-2, -1.55, 0.28}, {0, 0, 8}));
    auto still = sim.scanAt(sim.pose());
    std::cout << "Initial scan: " << still->points.size() << " points\n";
    sim.setVelocity({{1.2, 0, 0}, {0, 0, 0.45}});
    for (int i = 0; i < 10; ++i) {
        auto data = sim.step(100ms);
        std::cout << ve::seconds(sim.time()) << " s | xyz " << sim.pose().p.transpose() << " | IMU "
                  << data.imu.size() << " | scans " << data.scans.size() << '\n';
    }
}
