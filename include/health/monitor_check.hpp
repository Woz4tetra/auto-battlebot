#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "data_structures/pose.hpp"
#include "health/link_report.hpp"
#include "health/performance_check.hpp"

namespace auto_battlebot {

struct MonitorTrack {
    std::string name;
    double sigma_m = 0.0;
    double speed_mps = 0.0;
};

struct FieldBox {
    double half_x = 0.0;
    double half_y = 0.0;
};

struct MonitorTick {
    double t = 0.0;
    bool autonomy_driving = false;
    std::optional<double> policy_linear;
    std::optional<double> sent_linear;
    std::optional<double> guard_scale;
    std::optional<int> guard_state;
    std::optional<FieldBox> field;
    std::optional<Pose2D> our_pose;
    bool our_heading_measured = false;
    bool opponent_expected = false;
    bool opponent_present = false;
    std::vector<MonitorTrack> tracks;
    std::optional<double> imu_yaw_rate_ccw_radps;
    std::optional<double> espnow_ack_percent;
    std::optional<double> command_age_ms;
    std::optional<FirmwareInfo> firmware;
    std::optional<uint16_t> host_protocol_version;
};

inline constexpr int kGuardStateTripped = 4;

struct CheckResult {
    PerformanceCheck check;
    WarningSeverity severity;
    std::string message;
    std::map<std::string, double> values;
};

class MonitorCheck {
   public:
    virtual ~MonitorCheck() = default;
    virtual void record(const MonitorTick &) {}
    virtual void evaluate(double now, std::vector<CheckResult> &firing) const = 0;
    virtual void prune(double) {}
};

}  // namespace auto_battlebot
