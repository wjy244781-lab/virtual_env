#pragma once
#include <virtual_env/simulator.hpp>
#include <functional>
#include <optional>

class QWidget;
class QPainter;
class QRect;
namespace ve {
struct Frame {
    Time time{};
    Pose body;
    Twist velocity;
    std::optional<Imu> imu;
    Cloud cloud;
    std::vector<Vec> trail;
};
struct Layers {
    bool environment = true, points = true, rays = false, trail = true, grid = true;
};
// Keep a pure white floor as a white backdrop in both views.
inline bool isWhiteFloor(const Surface& obj) {
    return obj.name == "floor" && obj.color.isOnes();
}
void drawMap(QPainter&, const QRect&, const Scene&, const Config&, const Frame&, Layers);
void saveMap(const Path&, const Scene&, const Config&, const Frame&);
class View3D {
public:
    View3D(QWidget* parent, const Scene&, const Config&);
    ~View3D();
    QWidget* widget();
    void update(const Frame&, Layers, int camera, bool resetCamera = false);
    std::function<void(double, double)> place;
    static void save(const Path&, const Scene&, const Config&, const Frame&);

private:
    struct Impl;
    std::unique_ptr<Impl> d;
};
class TopicBridge;
int desktop(int& argc, char** argv, const Config&, bool mapOnly, const Path& check, TopicBridge* bridge);
} // namespace ve
