#include <gtest/gtest.h>

#include <chrono>
#include <map>
#include <string>
#include <variant>

#include "health/monitor_publisher.hpp"

namespace auto_battlebot {
namespace {

constexpr double kTick = 0.02;
constexpr int kEvaluateTicks = 5;
constexpr int kPublishTicks = 25;

using Published = std::map<int, std::map<std::string, DiagnosticStatusSnapshot>>;

Published run_camera_link(int last_frame_before_gap, int first_frame_after_gap, int end_tick) {
    PerformanceMonitor monitor(PerformanceMonitorConfiguration{});
    DiagnosticsModuleLogger logger("performance_monitor",
                                   [] { return std::chrono::steady_clock::time_point{}; });
    MonitorPublisher publisher;
    monitor.set_link_expected(MonitorLink::CAMERA_FRAMES, true, 0.0);
    Published published;
    for (int i = 0; i <= end_tick; ++i) {
        const double t = i * kTick;
        if (i <= last_frame_before_gap || i >= first_frame_after_gap) {
            monitor.add_link_events(MonitorLink::CAMERA_FRAMES, t);
        }
        if (i % kEvaluateTicks == 0) monitor.evaluate(t);
        if (i % kPublishTicks == 0) {
            publisher.publish(monitor, logger, t);
            for (const auto &snapshot : logger.get_snapshots()) {
                if (!snapshot.is_repeat_of_earlier_message) {
                    published[i][snapshot.subsection] = snapshot;
                }
            }
            logger.clear();
        }
    }
    return published;
}

double value(const DiagnosticStatusSnapshot &snapshot, const std::string &key) {
    return std::get<double>(snapshot.values.at(key));
}

TEST(MonitorPublisherTest, SilenceThatStartsAndEndsBetweenPublishesReachesTheNextPublish) {
    const Published published = run_camera_link(202, 232, 275);

    const DiagnosticStatusSnapshot &before = published.at(225).at("camera_frames_link");
    EXPECT_EQ(before.level, DiagnosticLevel::OK);

    const DiagnosticStatusSnapshot &red = published.at(250).at("camera_frames_link");
    EXPECT_EQ(red.level, DiagnosticLevel::ERROR);
    EXPECT_NEAR(value(red, "start_s"), 4.6, 1e-9);
    EXPECT_NEAR(value(red, "end_s"), 4.7, 1e-9);
    EXPECT_NEAR(value(red, "duration_s"), 0.1, 1e-9);
    EXPECT_NE(red.message.find("silent"), std::string::npos);

    const DiagnosticStatusSnapshot &after = published.at(275).at("camera_frames_link");
    EXPECT_EQ(after.level, DiagnosticLevel::OK);
    EXPECT_EQ(after.message, "cleared");
    EXPECT_NEAR(value(after, "end_s"), 4.7, 1e-9);
}

TEST(MonitorPublisherTest, WarningPublishedWhileActiveIsClearedOnceItEnds) {
    const Published published = run_camera_link(202, 262, 300);

    const DiagnosticStatusSnapshot &active = published.at(250).at("camera_frames_link");
    EXPECT_EQ(active.level, DiagnosticLevel::ERROR);
    EXPECT_FALSE(active.values.contains("end_s"));

    const DiagnosticStatusSnapshot &cleared = published.at(275).at("camera_frames_link");
    EXPECT_EQ(cleared.level, DiagnosticLevel::OK);
    EXPECT_EQ(cleared.message, "cleared");
    EXPECT_NEAR(value(cleared, "start_s"), 4.6, 1e-9);
    EXPECT_NEAR(value(cleared, "end_s"), 5.3, 1e-9);

    EXPECT_EQ(published.at(300).at("camera_frames_link").message, "");
}

}  // namespace
}  // namespace auto_battlebot
