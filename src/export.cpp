#include <virtual_env/simulator.hpp>
#include <fstream>
#include <iomanip>

namespace ve {
namespace {
std::ofstream openNew(const Path& path) {
    if (std::filesystem::exists(path))
        throw std::runtime_error("Refusing to overwrite " + path.string());
    std::ofstream out(path, std::ios::binary);
    if (!out)
        throw std::runtime_error("Cannot write " + path.string());
    out.exceptions(std::ios::failbit | std::ios::badbit);
    out << std::setprecision(16);
    return out;
}
void vec(std::ostream& out, const Vec& v) {
    out << ',' << v.x() << ',' << v.y() << ',' << v.z();
}
void pose(std::ostream& out, const Pose& p) {
    vec(out, p.p);
    out << ',' << p.q.x() << ',' << p.q.y() << ',' << p.q.z() << ',' << p.q.w();
}
} // namespace
void writeCloud(const Scan& scan, const Path& file) {
    auto out = openNew(file);
    out << "# .PCD v0.7\nVERSION 0.7\n"
        << "FIELDS x y z intensity ring column offset_ns range object_id dx dy dz wx wy wz\n"
        << "SIZE 4 4 4 4 2 2 4 4 4 4 4 4 4 4 4\nTYPE F F F F U U U F I F F F F F F\n"
        << "COUNT 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1\nWIDTH " << scan.points.size()
        << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS " << scan.points.size() << "\nDATA binary\n";
    auto emit = [&](const auto& x) { out.write(reinterpret_cast<const char*>(&x), sizeof(x)); };
    for (const auto& p : scan.points) {
        out.write(reinterpret_cast<const char*>(p.raw.data()), 12);
        emit(p.intensity);
        emit(p.ring);
        emit(p.column);
        emit(p.offset_ns);
        emit(p.range);
        emit(static_cast<int32_t>(p.object_id));
        out.write(reinterpret_cast<const char*>(p.deskewed.data()), 12);
        out.write(reinterpret_cast<const char*>(p.world.data()), 12);
    }
    out.close();
}
struct Recorder::Impl {
    Path dir;
    std::ofstream imu, truth, frames;
    explicit Impl(const Path& d) : dir(d) {
        std::filesystem::create_directories(dir);
        if (!std::filesystem::is_empty(dir))
            throw std::runtime_error("Recording directory must be empty: " + dir.string());
        imu = openNew(dir / "imu.csv");
        truth = openNew(dir / "ground_truth.csv");
        frames = openNew(dir / "scans.csv");
        imu << "stamp_ns,ax,ay,az,gx,gy,gz\n";
        truth << "stamp_ns,x,y,z,qx,qy,qz,qw,vx,vy,vz,wx,wy,wz\n";
        frames << "start_ns,end_ns,points,file,lidar_x,lidar_y,lidar_z,qx,qy,qz,qw\n";
    }
};
Recorder::Recorder(const Path& dir) : data_(std::make_unique<Impl>(dir)) {}
Recorder::~Recorder() = default;
void Recorder::write(const Samples& data) {
    auto& d = *data_;
    for (const auto& s : data.imu) {
        d.imu << s.stamp.count();
        vec(d.imu, s.acceleration);
        vec(d.imu, s.angular_velocity);
        d.imu << '\n';
        d.truth << s.stamp.count();
        pose(d.truth, s.truth);
        vec(d.truth, s.velocity.linear);
        vec(d.truth, s.velocity.angular);
        d.truth << '\n';
    }
    for (const auto& s : data.scans) {
        std::string name = "cloud_" + std::to_string(s->start.count()) + ".pcd";
        writeCloud(*s, d.dir / name);
        d.frames << s->start.count() << ',' << s->end.count() << ',' << s->points.size() << ',' << name;
        pose(d.frames, s->reference);
        d.frames << '\n';
    }
    d.imu.flush();
    d.truth.flush();
    d.frames.flush();
}
} // namespace ve
