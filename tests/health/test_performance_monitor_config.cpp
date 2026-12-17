#include <gtest/gtest.h>
#include <toml++/toml.h>

#include <string>
#include <vector>

#include "config/config_parser.hpp"
#include "health/performance_monitor_config.hpp"

namespace auto_battlebot {
namespace {

PerformanceMonitorConfiguration load(const std::string &text, std::vector<std::string> &sections) {
    return load_performance_monitor_from_toml(toml::parse(text), sections);
}

TEST(PerformanceMonitorConfigTest, MissingSectionKeepsTheDefaults) {
    std::vector<std::string> sections;
    const auto config = load("", sections);
    EXPECT_TRUE(config.enable);
    EXPECT_DOUBLE_EQ(config.window_s, 5.0);
    EXPECT_DOUBLE_EQ(config.slew_difference, 0.2);
    EXPECT_DOUBLE_EQ(config.tracking_coverage_min, 0.85);
    EXPECT_TRUE(sections.empty());
}

TEST(PerformanceMonitorConfigTest, ProfileOverridesAThreshold) {
    std::vector<std::string> sections;
    const auto config = load(
        "[performance_monitor]\nyaw_min_pairs = 40\n"
        "[performance_monitor.links.crsf_telemetry]\nmax_age_s = 4.0\n",
        sections);
    EXPECT_DOUBLE_EQ(config.link(MonitorLink::CRSF_TELEMETRY).max_age_s, 4.0);
    EXPECT_DOUBLE_EQ(config.link(MonitorLink::CRSF_TELEMETRY).min_rate_hz,
                     link_spec(MonitorLink::CRSF_TELEMETRY).limits.min_rate_hz);
    EXPECT_EQ(config.yaw_min_pairs, 40);
    EXPECT_EQ(sections, std::vector<std::string>{"performance_monitor"});
}

TEST(PerformanceMonitorConfigTest, LinkDefaultsComeFromTheSpecTable) {
    std::vector<std::string> sections;
    const auto config = load("[performance_monitor]\nwindow_s = 5.0\n", sections);
    for (const LinkSpec &spec : kLinkSpecs) {
        EXPECT_DOUBLE_EQ(config.link(spec.link).min_rate_hz, spec.limits.min_rate_hz);
        EXPECT_DOUBLE_EQ(config.link(spec.link).max_age_s, spec.limits.max_age_s);
    }
}

TEST(PerformanceMonitorConfigTest, UnknownLinkIsRefused) {
    std::vector<std::string> sections;
    EXPECT_THROW(load("[performance_monitor.links.camera]\nmax_age_s = 1.0\n", sections),
                 ConfigValidationError);
}

TEST(PerformanceMonitorConfigTest, TypoedLinkKeyIsRefused) {
    std::vector<std::string> sections;
    EXPECT_THROW(load("[performance_monitor.links.imu]\nmax_age = 1.0\n", sections),
                 ConfigValidationError);
}

TEST(PerformanceMonitorConfigTest, FlatLinkKeyIsRefused) {
    std::vector<std::string> sections;
    EXPECT_THROW(load("[performance_monitor]\nimu_max_age_s = 1.0\n", sections),
                 ConfigValidationError);
}

TEST(PerformanceMonitorConfigTest, NonPositiveLinkAgeIsRefused) {
    std::vector<std::string> sections;
    EXPECT_THROW(load("[performance_monitor.links.imu]\nmax_age_s = 0.0\n", sections),
                 ConfigValidationError);
}

TEST(PerformanceMonitorConfigTest, TypoedKeyIsRefused) {
    std::vector<std::string> sections;
    EXPECT_THROW(load("[performance_monitor]\nslew_diference = 0.3\n", sections),
                 ConfigValidationError);
}

TEST(PerformanceMonitorConfigTest, NonPositiveWindowIsRefused) {
    std::vector<std::string> sections;
    EXPECT_THROW(load("[performance_monitor]\nwindow_s = 0.0\n", sections), ConfigValidationError);
}

}  // namespace
}  // namespace auto_battlebot
