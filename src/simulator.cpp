#include "parse.hpp"
#include <algorithm>
#include <random>
#include <limits>

namespace ve {
using namespace std::chrono_literals;
namespace {
Time due(int64_t index, int hz) {
    // Compute deadlines from the epoch; no accumulated round-off at 30 Hz, etc.
    return std::chrono::seconds(index / hz) + Time((index % hz) * 1000000000LL / hz);
}
Pose integrate(const Pose& begin, const Twist& v, double dt) {
    // SE(3) exponential for constant body twist, including translation along arcs.
    const Vec w = v.angular * dt, u = v.linear * dt;
    const double a = w.norm();
    if (a == 0)
        return {begin.point(u), begin.q};
    const double b = a < 1e-4 ? .5 - a * a / 24 : (1 - std::cos(a)) / (a * a);
    const double c = a < 1e-4 ? 1. / 6 - a * a / 120 : (a - std::sin(a)) / (a * a * a);
    const Vec wxu = w.cross(u);
    return {begin.point(u + b * wxu + c * w.cross(wxu)),
            (begin.q * Eigen::AngleAxisd(a, w / a)).normalized()};
}
Vec approach(Vec old, Vec target, double limit, double dt) {
    Vec diff = target - old;
    if (!limit || diff.norm() <= limit * dt)
        return target;
    return old + diff.normalized() * (limit * dt);
}
struct Segment {
    Time start;
    Pose pose;
    Twist twist;
};
} // namespace

struct Simulator::Impl {
    Config cfg;
    Scene world;
    Pose body;
    Twist cmd, actual;
    Time now{}, previous_imu{}, frame_start{};
    int64_t imu_index = 1, scan_index = 1;
    Vec last_sensor_v = Vec::Zero();
    std::vector<Segment> history;
    std::vector<Vec> rays;
    std::mt19937 imu_rng;
    std::normal_distribution<double> gaussian;

    explicit Impl(Config c) : cfg(std::move(c)), world(cfg.scene) {
        cfg.validate();
        for (int col = 0; col < cfg.columns; ++col) {
            double a = 360 * deg * col / cfg.columns;
            for (double b : cfg.elevation_deg)
                rays.emplace_back(std::cos(a) * std::cos(b * deg), std::sin(a) * std::cos(b * deg),
                                  std::sin(b * deg));
        }
        reset(cfg.initial);
    }
    void reset(Pose pose) {
        parse::checkPose(pose);
        now = previous_imu = frame_start = 0ns;
        imu_index = scan_index = 1;
        last_sensor_v.setZero();
        body = pose;
        actual = {};
        cmd = cfg.command;
        history.clear();
        imu_rng.seed(cfg.seed);
        gaussian.reset();
    }
    void advance(Time until) {
        const double dt = seconds(until - now);
        Twist next{approach(actual.linear, cmd.linear, cfg.max_accel, dt),
                   approach(actual.angular, cmd.angular, cfg.max_alpha, dt)};
        Twist average = next;
        if (cfg.max_accel)
            average.linear = (next.linear + actual.linear) * .5;
        if (cfg.max_alpha)
            average.angular = (next.angular + actual.angular) * .5;
        if (cfg.rolling)
            history.push_back({now, body, average});
        body = integrate(body, average, dt);
        actual = next;
        now = until;
    }
    Imu sampleImu() {
        const auto& mount = cfg.imu_mount;
        // Velocity at the IMU origin expressed in body axes. Taking its derivative
        // in that rotating frame also requires the transport term omega x v.
        Vec v = actual.linear + actual.angular.cross(mount.p);
        Vec accel = (v - last_sensor_v) / seconds(now - previous_imu) + actual.angular.cross(v);
        Vec specific = mount.q.conjugate() * (accel - body.q.conjugate() * cfg.gravity);
        Vec gyro = mount.q.conjugate() * actual.angular;
        for (int j = 0; j < 3; ++j) {
            specific[j] += cfg.accel_bias[j] + cfg.accel_sigma * gaussian(imu_rng);
            gyro[j] += cfg.gyro_bias[j] + cfg.gyro_sigma * gaussian(imu_rng);
        }
        last_sensor_v = v;
        previous_imu = now;
        return {now, specific, gyro, body, actual};
    }
    Cloud scan(Pose pose, bool rolling) const {
        const auto started = std::chrono::steady_clock::now();
        auto out = std::make_shared<Scan>();
        out->start = rolling ? frame_start : now;
        out->end = now;
        out->columns.resize(cfg.columns);
        std::vector<uint32_t> offsets(cfg.columns);
        size_t seg = 0;
        for (int col = 0; col < cfg.columns; ++col) {
            Time offset = (out->end - out->start) * col / cfg.columns;
            offsets[col] = offset.count();
            if (rolling) {
                Time stamp = out->start + offset;
                while (seg + 1 < history.size() && history[seg + 1].start <= stamp)
                    ++seg;
                const auto& s = history[seg];
                pose = integrate(s.pose, s.twist, seconds(stamp - s.start));
            }
            out->columns[col] = pose * cfg.lidar_mount;
        }
        out->reference = out->columns.front();
        out->points.resize(rays.size());
        const int rings = cfg.elevation_deg.size();
        const int workers = cfg.workers;
        const auto& objects = world.surfaces();
        const auto refInv = out->reference.q.conjugate().toRotationMatrix();
// Each thread owns whole columns. Compact in acquisition order afterwards.
#pragma omp parallel for schedule(static) num_threads(workers) if (rays.size() >= 2048)
        for (int col = 0; col < cfg.columns; ++col) {
            const auto& sensor = out->columns[col];
            const auto R = sensor.q.toRotationMatrix();
            std::minstd_rand rng;
            std::normal_distribution<double> noise;
            if (cfg.range_sigma > 0) {
                uint64_t seed = static_cast<uint64_t>(out->start.count()) + uint64_t(col) * 2654435761u;
                rng.seed((seed ^ (seed >> 32)) ^ cfg.seed);
            }
            for (int r = 0; r < rings; ++r) {
                size_t idx = col * rings + r;
                auto& pt = out->points[idx];
                pt.object_id = -1;
                Vec dir = R * rays[idx];
                Hit hit = world.cast(sensor.p, dir, cfg.max_range);
                // Occlusion is evaluated before the minimum-range dead zone.
                if (hit.object < 0 || hit.range < cfg.min_range)
                    continue;
                double d = hit.range;
                if (cfg.range_sigma > 0)
                    d += cfg.range_sigma * noise(rng);
                if (d < cfg.min_range || d > cfg.max_range)
                    continue;
                Vec worldPoint = sensor.p + d * dir;
                pt.raw = (d * rays[idx]).cast<float>();
                pt.world = worldPoint.cast<float>();
                pt.deskewed = (refInv * (worldPoint - out->reference.p)).cast<float>();
                pt.object_id = hit.object;
                pt.offset_ns = offsets[col];
                pt.range = d;
                pt.ring = r;
                pt.column = col;
                pt.intensity = objects[hit.object].reflectivity;
            }
        }
        std::erase_if(out->points, [](const Point& pt) { return pt.object_id < 0; });
        out->compute_ms =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
        return out;
    }
};

Simulator::Simulator(Config cfg) : impl_(std::make_unique<Impl>(std::move(cfg))) {}
Simulator::~Simulator() = default;
const Config& Simulator::config() const {
    return impl_->cfg;
}
const Scene& Simulator::scene() const {
    return impl_->world;
}
Time Simulator::time() const {
    return impl_->now;
}
Pose Simulator::pose() const {
    return impl_->body;
}
Twist Simulator::velocity() const {
    return impl_->actual;
}
void Simulator::reset(Pose pose) {
    impl_->reset(pose);
}
void Simulator::setVelocity(Twist cmd) {
    if (!cmd.angular.allFinite() || !cmd.linear.allFinite())
        throw std::invalid_argument("Non-finite velocity");
    impl_->cmd = cmd;
}
Cloud Simulator::scanAt(Pose pose) const {
    parse::checkPose(pose);
    return impl_->scan(pose, false);
}
Samples Simulator::step(Time dt) {
    auto& s = *impl_;
    if (dt < 0ns || dt > Time::max() - s.now - 1s)
        throw std::invalid_argument("Invalid timestep");
    Samples result;
    const auto end = s.now + dt;
    while (s.now < end) {
        auto imu = due(s.imu_index, s.cfg.imu_hz), lidar = due(s.scan_index, s.cfg.scan_hz);
        s.advance(std::min({s.now + 1ms, end, imu, lidar}));
        if (s.now == imu) {
            result.imu.push_back(s.sampleImu());
            ++s.imu_index;
        }
        if (s.now == lidar) {
            result.scans.push_back(s.scan(s.body, s.cfg.rolling));
            s.frame_start = s.now;
            s.history.clear();
            ++s.scan_index;
        }
    }
    return result;
}
} // namespace ve
