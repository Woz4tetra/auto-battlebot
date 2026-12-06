#pragma once

#include <string>

#include "health/link_report.hpp"

namespace auto_battlebot {

enum class WarningSeverity { WARN, RED };

enum class PerformanceCheck {
    CAMERA_FRAMES_LINK,
    PERCEPTION_LINK,
    FILTER_LINK,
    TRANSMIT_LINK,
    CRSF_TELEMETRY_LINK,
    ESPNOW_LINK,
    IMU_LINK,
    RELAY_PUBLISH_LINK,
    SLEW_BINDING,
    GUARD_BINDING,
    CALIBRATION,
    PHANTOM_TRACK,
    YAW_RATE_DISAGREEMENT,
    THERMAL_TRIP,
    FIRMWARE_PROTOCOL,
    OUR_TRACKING,
    OPPONENT_TRACKING,
};

std::string check_name(PerformanceCheck check);
std::string link_name(MonitorLink link);

}  // namespace auto_battlebot
