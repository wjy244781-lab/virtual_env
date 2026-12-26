#pragma once
#include <virtual_env/simulator.hpp>
#include <optional>

namespace ve {
// One caller (the simulation thread) owns the command and sensor stream.
// No dependency on Qt or the ROS headers in the simulator.
class TopicBridge {
public:
    virtual ~TopicBridge() = default;
    virtual bool ok() const = 0;
    virtual void reset() = 0;
    virtual std::optional<Twist> poll() = 0;
    virtual void publish(const Samples& samples) = 0;
};
std::unique_ptr<TopicBridge> connectRos(const Config&);
} // namespace ve
