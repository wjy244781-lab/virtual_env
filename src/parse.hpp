#pragma once
#include <virtual_env/simulator.hpp>
#include <yaml-cpp/yaml.h>

namespace ve::parse {
inline Vec vec(const YAML::Node& n, Vec fallback = Vec::Zero()) {
    if (!n)
        return fallback;
    auto v = n.as<std::array<double, 3>>();
    Vec out{v[0], v[1], v[2]};
    if (!out.allFinite())
        throw std::invalid_argument("Non-finite XYZ values");
    return out;
}
inline Pose pose(const YAML::Node& n) {
    if (!n)
        return {};
    return Pose::fromDegrees(vec(n["xyz"]), vec(n["rpy_deg"]));
}
inline void checkPose(const Pose& pose) {
    if (!pose.p.allFinite() || !pose.q.coeffs().allFinite() || std::abs(pose.q.norm() - 1) > 1e-7)
        throw std::invalid_argument("Pose needs a finite position and normalized quaternion");
}
} // namespace ve::parse
