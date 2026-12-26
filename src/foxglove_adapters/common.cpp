#include "foxglove_adapters/common.hpp"

#include <algorithm>
#include <cmath>

namespace auto_battlebot {
namespace foxglove_adapters {

foxglove::schemas::Timestamp to_timestamp(double stamp_seconds) {
    foxglove::schemas::Timestamp ts;
    if (!(stamp_seconds > 0.0)) return ts;
    const double whole = std::floor(stamp_seconds);
    ts.sec = static_cast<uint32_t>(whole);
    const auto nsec = static_cast<int64_t>(std::llround((stamp_seconds - whole) * 1e9));
    ts.nsec = static_cast<uint32_t>(std::clamp<int64_t>(nsec, 0, 999999999));
    return ts;
}

foxglove::schemas::Duration to_duration(double seconds) {
    foxglove::schemas::Duration d;
    const double whole = std::floor(seconds);
    d.sec = static_cast<int32_t>(whole);
    const auto nsec = static_cast<int64_t>(std::llround((seconds - whole) * 1e9));
    d.nsec = static_cast<uint32_t>(std::clamp<int64_t>(nsec, 0, 999999999));
    return d;
}

foxglove::schemas::Color to_color(float r, float g, float b, float a) {
    foxglove::schemas::Color c;
    c.r = r;
    c.g = g;
    c.b = b;
    c.a = a;
    return c;
}

foxglove::schemas::Color to_color(const ColorRGBf &color, float alpha) {
    return to_color(color.r, color.g, color.b, alpha);
}

foxglove::schemas::Pose to_pose(const Pose &pose) {
    foxglove::schemas::Pose out;
    out.position = to_vector3(pose.position.x, pose.position.y, pose.position.z);
    out.orientation =
        to_quaternion(pose.rotation.w, pose.rotation.x, pose.rotation.y, pose.rotation.z);
    return out;
}

foxglove::schemas::Pose identity_pose() {
    foxglove::schemas::Pose out;
    out.position = to_vector3(0.0, 0.0, 0.0);
    out.orientation = to_quaternion(1.0, 0.0, 0.0, 0.0);
    return out;
}

foxglove::schemas::Pose pose_at(double x, double y, double z) {
    foxglove::schemas::Pose out;
    out.position = to_vector3(x, y, z);
    out.orientation = to_quaternion(1.0, 0.0, 0.0, 0.0);
    return out;
}

}  // namespace foxglove_adapters
}  // namespace auto_battlebot
