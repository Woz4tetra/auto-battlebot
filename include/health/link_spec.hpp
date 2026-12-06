#pragma once

#include <array>
#include <cstddef>

#include "health/link_report.hpp"
#include "health/performance_check.hpp"

namespace auto_battlebot {

struct LinkLimits {
    double min_rate_hz = 0.0;
    double max_age_s = 0.0;
};

struct LinkSpec {
    MonitorLink link;
    PerformanceCheck check;
    LinkLimits limits;
};

inline constexpr std::array<LinkSpec, kMonitorLinkCount> kLinkSpecs{{
    {MonitorLink::CAMERA_FRAMES, PerformanceCheck::CAMERA_FRAMES_LINK, {10.0, 0.5}},
    {MonitorLink::PERCEPTION, PerformanceCheck::PERCEPTION_LINK, {10.0, 0.5}},
    {MonitorLink::FILTER, PerformanceCheck::FILTER_LINK, {10.0, 0.5}},
    {MonitorLink::TRANSMIT, PerformanceCheck::TRANSMIT_LINK, {10.0, 0.25}},
    {MonitorLink::CRSF_TELEMETRY, PerformanceCheck::CRSF_TELEMETRY_LINK, {0.1, 10.0}},
    {MonitorLink::ESPNOW, PerformanceCheck::ESPNOW_LINK, {50.0, 0.25}},
    {MonitorLink::IMU, PerformanceCheck::IMU_LINK, {50.0, 0.25}},
    {MonitorLink::RELAY_PUBLISH, PerformanceCheck::RELAY_PUBLISH_LINK, {5.0, 1.0}},
}};

constexpr bool link_specs_follow_link_order() {
    for (size_t i = 0; i < kLinkSpecs.size(); ++i) {
        if (static_cast<size_t>(kLinkSpecs[i].link) != i) return false;
    }
    return true;
}
static_assert(link_specs_follow_link_order(), "kLinkSpecs needs one row per MonitorLink, in order");

constexpr const LinkSpec &link_spec(MonitorLink link) {
    return kLinkSpecs[static_cast<size_t>(link)];
}

constexpr PerformanceCheck link_check(MonitorLink link) { return link_spec(link).check; }

constexpr std::array<LinkLimits, kMonitorLinkCount> default_link_limits() {
    std::array<LinkLimits, kMonitorLinkCount> limits{};
    for (size_t i = 0; i < kLinkSpecs.size(); ++i) limits[i] = kLinkSpecs[i].limits;
    return limits;
}

}  // namespace auto_battlebot
