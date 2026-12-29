#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <map>
#include <mcap/reader.hpp>
#include <memory>
#include <string>

#include "../scratch_recordings.hpp"
#include "auto_battlebot/msg/diagnostics.pb.h"
#include "diagnostics_logger/foxglove_diagnostics_backend.hpp"
#include "health/monitor_publisher.hpp"
#include "mcap_recorder/mcap_recorder.hpp"

namespace auto_battlebot {
namespace {

constexpr double kTickS = 0.05;
constexpr int kEvaluateTicks = 2;
constexpr int kPublishTicks = 10;
constexpr double kOutsideX = 0.9;

MonitorTick tick_outside_the_field_beside_a_phantom(double t) {
    MonitorTick tick;
    tick.t = t;
    tick.autonomy_driving = true;
    tick.field = Size{.x = 1.5, .y = 1.5};
    tick.our_pose = Pose2D{kOutsideX, 0.0, 0.0};
    tick.tracks = {{.name = "neutral_robot_1", .sigma_m = 122.0, .speed_mps = 0.0}};
    return tick;
}

std::map<std::string, msg::DiagnosticSection> last_recorded_sections(
    const std::filesystem::path &path) {
    std::map<std::string, msg::DiagnosticSection> sections;
    mcap::McapReader reader;
    EXPECT_TRUE(reader.open(path.string()).ok());
    for (const auto &view : reader.readMessages()) {
        if (view.channel->topic != "/diagnostics/performance_monitor") continue;
        msg::Diagnostics message;
        EXPECT_TRUE(
            message.ParseFromArray(view.message.data, static_cast<int>(view.message.dataSize)));
        for (const auto &[name, section] : message.sections()) sections[name] = section;
    }
    return sections;
}

TEST(MonitorRecordingTest, CalibrationAndPhantomWarningsReachTheMcap) {
    const auto dir = make_scratch_recordings_dir("monitor_recording");
    auto recorder = std::make_shared<McapRecorder>("monitor_recording", dir);
    const auto path = recorder->file_path();
    {
        FoxgloveDiagnosticsBackend backend(nullptr, recorder);
        PerformanceMonitor monitor(PerformanceMonitorConfiguration{});
        DiagnosticsModuleLogger logger("performance_monitor",
                                       [] { return std::chrono::steady_clock::time_point{}; });
        MonitorPublisher publisher;
        for (int i = 0; i <= 100; ++i) {
            const double t = i * kTickS;
            monitor.record_tick(tick_outside_the_field_beside_a_phantom(t));
            if (i % kEvaluateTicks == 0) monitor.evaluate(t);
            if (i % kPublishTicks != 0) continue;
            publisher.publish(monitor, logger, t);
            backend.receive(logger.get_snapshots());
            logger.clear();
        }
    }
    recorder->close();

    const auto sections = last_recorded_sections(path);
    std::filesystem::remove_all(dir);
    ASSERT_TRUE(sections.contains("calibration"));
    const msg::DiagnosticSection &calibration = sections.at("calibration");
    EXPECT_EQ(calibration.level(), msg::DIAGNOSTIC_LEVEL_WARN);
    EXPECT_EQ(calibration.message(), "our robot is outside the field box");
    EXPECT_DOUBLE_EQ(calibration.values().at("fraction").number(), 1.0);
    EXPECT_TRUE(calibration.values().contains("start_s"));

    ASSERT_TRUE(sections.contains("phantom_track"));
    const msg::DiagnosticSection &phantom = sections.at("phantom_track");
    EXPECT_EQ(phantom.level(), msg::DIAGNOSTIC_LEVEL_WARN);
    EXPECT_NE(phantom.message().find("neutral_robot_1"), std::string::npos);
    EXPECT_DOUBLE_EQ(phantom.values().at("sigma_m").number(), 122.0);
}

}  // namespace
}  // namespace auto_battlebot
