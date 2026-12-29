#pragma once

#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "auto_battlebot/msg/link/link.pb.h"
#include "data_structures/command_feedback.hpp"

namespace auto_battlebot {

class RobotClockOffset {
   public:
    void add(double robot_s, double arrival_s);
    double seconds() const;

   private:
    static constexpr double kNever = std::numeric_limits<double>::infinity();

    double older_minimum_s_ = kNever;
    double newer_minimum_s_ = kNever;
    std::optional<double> period_start_s_;
};

class YawRateSampler {
   public:
    void add(const msg::link::Telemetry &telemetry, double arrival_s);
    std::vector<YawRateSample> take(double now_s);

   private:
    struct Reading {
        double robot_s = 0.0;
        double ccw_radps = 0.0;
    };

    RobotClockOffset clock_offset_;
    double last_robot_s_ = 0.0;
    std::string last_imu_reading_;
    std::vector<Reading> pending_;
};

std::optional<double> espnow_yaw_rate_ccw_radps(const msg::link::Telemetry &telemetry);

}  // namespace auto_battlebot
