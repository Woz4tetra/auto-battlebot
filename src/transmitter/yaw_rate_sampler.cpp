#include "transmitter/yaw_rate_sampler.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <utility>

namespace auto_battlebot {
namespace {
constexpr double kOffsetPeriodS = 5.0;
constexpr double kRebootBackstepS = 1.0;
}  // namespace

void RobotClockOffset::add(double robot_s, double arrival_s) {
    if (!period_start_s_ || arrival_s - *period_start_s_ >= kOffsetPeriodS) {
        older_minimum_s_ = std::exchange(newer_minimum_s_, kNever);
        period_start_s_ = arrival_s;
    }
    newer_minimum_s_ = std::min(newer_minimum_s_, arrival_s - robot_s);
}

double RobotClockOffset::seconds() const { return std::min(older_minimum_s_, newer_minimum_s_); }

std::optional<double> espnow_yaw_rate_ccw_radps(const msg::link::Telemetry &telemetry) {
    if (!std::isfinite(telemetry.yaw_rate())) return std::nullopt;
    return -telemetry.yaw_rate() * std::numbers::pi / 180.0;
}

void YawRateSampler::add(const msg::link::Telemetry &telemetry, double arrival_s) {
    const double robot_s = telemetry.timestamp_ms() / 1000.0;
    const bool rebooted = robot_s < last_robot_s_ - kRebootBackstepS;
    if (rebooted) *this = YawRateSampler{};
    last_robot_s_ = robot_s;
    clock_offset_.add(robot_s, arrival_s);

    const std::optional<double> ccw_radps = espnow_yaw_rate_ccw_radps(telemetry);
    if (!ccw_radps) return;
    std::string imu_reading =
        telemetry.imu().SerializeAsString() + std::to_string(telemetry.yaw_rate());
    if (imu_reading == last_imu_reading_) return;
    last_imu_reading_ = std::move(imu_reading);
    pending_.push_back({robot_s, *ccw_radps});
}

std::vector<YawRateSample> YawRateSampler::take(double now_s) {
    std::vector<YawRateSample> samples;
    samples.reserve(pending_.size());
    for (const Reading &reading : pending_) {
        samples.push_back({now_s - (reading.robot_s + clock_offset_.seconds()), reading.ccw_radps});
    }
    pending_.clear();
    return samples;
}

}  // namespace auto_battlebot
