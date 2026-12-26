#include <gtest/gtest.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <thread>

#include "diagnostics_logger/test_diagnostics_logger.hpp"
#include "health/health_logger.hpp"

namespace auto_battlebot {
namespace {

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

constexpr auto kLongestLoopStall = 100ms;

class DirectoryPrependedToPath {
   public:
    explicit DirectoryPrependedToPath(const std::filesystem::path& directory)
        : previous_(std::getenv("PATH")) {
        ::setenv("PATH", (directory.string() + ":" + previous_).c_str(), 1);
    }
    ~DirectoryPrependedToPath() { ::setenv("PATH", previous_.c_str(), 1); }

   private:
    std::string previous_;
};

class FakeTegrastats {
   public:
    explicit FakeTegrastats(const std::string& seconds_before_first_line)
        : directory_(std::filesystem::temp_directory_path() /
                     ("fake_tegrastats_" + std::to_string(::getpid()))) {
        std::filesystem::create_directories(directory_);
        const std::filesystem::path script = directory_ / "tegrastats";
        std::ofstream(script) << "#!/bin/sh\nsleep " << seconds_before_first_line
                              << "\nwhile :; do echo 'RAM 2048/15656MB (lfb 4x4MB) CPU "
                                 "[10%@729,20%@729] GR3D_FREQ 5% cpu@41.5C tj@43C'; "
                                 "sleep 0.05; done\n";
        std::filesystem::permissions(script, std::filesystem::perms::owner_all);
        path_.emplace(directory_);
    }
    ~FakeTegrastats() { std::filesystem::remove_all(directory_); }

   private:
    std::filesystem::path directory_;
    std::optional<DirectoryPrependedToPath> path_;
};

HealthConfiguration enabled_config(int sample_period_ms) {
    HealthConfiguration config;
    config.enable = true;
    config.sample_period_ms = sample_period_ms;
    return config;
}

HealthSample sample_with_section(const std::string& name) {
    HealthSample sample;
    sample.warning(name, {{"value", 7}}, "from the worker");
    return sample;
}

std::optional<DiagnosticStatusSnapshot> logged_section(const std::string& name) {
    for (const auto& snapshot : DiagnosticsLogger::get_logger("health")->get_snapshots()) {
        if (snapshot.subsection == name) return snapshot;
    }
    return std::nullopt;
}

struct LoopResult {
    std::optional<DiagnosticStatusSnapshot> section;
    Clock::duration longest_call{};
};

LoopResult run_loop_until_logged(HealthLogger& health, const std::string& name) {
    LoopResult result;
    const auto deadline = Clock::now() + 10s;
    while (!result.section && Clock::now() < deadline) {
        const auto start = Clock::now();
        health.maybe_log();
        result.longest_call = std::max(result.longest_call, Clock::now() - start);
        result.section = logged_section(name);
        std::this_thread::sleep_for(5ms);
    }
    return result;
}

class HealthLoggerTest : public ::testing::Test {
   protected:
    void SetUp() override {
        TestDiagnosticsLogger::reset();
        TestDiagnosticsLogger::enable_test_mode();
        DiagnosticsLogger::initialize({});
    }
    void TearDown() override { TestDiagnosticsLogger::reset(); }
};

TEST_F(HealthLoggerTest, SilentTegrastatsDoesNotStallTheLoopAndItsValuesStillArrive) {
    FakeTegrastats tegrastats("0.2");
    HealthConfiguration config = enabled_config(50);
    config.tegrastats_enable = true;
    HealthLogger health(config);

    const LoopResult result = run_loop_until_logged(health, "tegrastats");

    EXPECT_LT(result.longest_call, kLongestLoopStall);
    ASSERT_TRUE(result.section.has_value());
    EXPECT_EQ(result.section->level, DiagnosticLevel::OK);
    EXPECT_EQ(result.section->values.count("ram_used_mb"), 1u);
    EXPECT_EQ(result.section->values.count("cpu_avg_util_percent"), 1u);
    ASSERT_TRUE(health.soc_temperature_c().has_value());
    EXPECT_DOUBLE_EQ(*health.soc_temperature_c(), 43.0);
}

TEST_F(HealthLoggerTest, NothingIsLoggedUntilTheSampleFinishes) {
    std::promise<void> finish;
    std::shared_future<void> finished = finish.get_future().share();
    HealthLogger health(enabled_config(10), [finished] {
        finished.wait_for(5s);
        return sample_with_section("probe");
    });

    const auto start = Clock::now();
    for (int i = 0; i < 3; ++i) health.maybe_log();
    EXPECT_LT(Clock::now() - start, kLongestLoopStall);
    EXPECT_FALSE(logged_section("probe").has_value());

    finish.set_value();
    const LoopResult result = run_loop_until_logged(health, "probe");
    ASSERT_TRUE(result.section.has_value());
    EXPECT_EQ(result.section->level, DiagnosticLevel::WARN);
    EXPECT_EQ(result.section->message, "from the worker");
}

TEST_F(HealthLoggerTest, TemperatureAndComputeModeHoldWhenALaterSampleLacksThem) {
    std::atomic<bool> first_was_logged{false};
    HealthLogger health(enabled_config(5), [&first_was_logged] {
        if (first_was_logged) return sample_with_section("later");
        HealthSample sample = sample_with_section("first");
        sample.soc_temperature_c = 51.0;
        sample.compute_mode = "MAXN";
        return sample;
    });

    ASSERT_TRUE(run_loop_until_logged(health, "first").section.has_value());
    first_was_logged = true;
    ASSERT_TRUE(run_loop_until_logged(health, "later").section.has_value());
    EXPECT_EQ(health.soc_temperature_c(), 51.0);
    EXPECT_EQ(health.get_last_compute_mode(), "MAXN");
}

TEST_F(HealthLoggerTest, DestructionDoesNotWaitOutTheSamplePeriod) {
    auto health = std::make_unique<HealthLogger>(enabled_config(60000),
                                                 [] { return sample_with_section("probe"); });
    ASSERT_TRUE(run_loop_until_logged(*health, "probe").section.has_value());

    const auto start = Clock::now();
    health.reset();
    EXPECT_LT(Clock::now() - start, 1s);
}

TEST_F(HealthLoggerTest, DisabledLoggerNeverSamples) {
    std::atomic<int> samples{0};
    HealthLogger health(HealthConfiguration{}, [&samples] {
        ++samples;
        return HealthSample{};
    });
    for (int i = 0; i < 5; ++i) health.maybe_log();
    std::this_thread::sleep_for(20ms);
    EXPECT_EQ(samples, 0);
}

TEST(ParseNvpmodelModeTest, TakesTheNameFromTheFirstPowerModeLine) {
    const auto mode = parse_nvpmodel_mode("NV Power Mode: MAXN\n0\n");
    ASSERT_TRUE(mode.has_value());
    EXPECT_EQ(*mode, "MAXN");
}

TEST(ParseNvpmodelModeTest, ReturnsNothingWhenTheOutputFormatChanges) {
    EXPECT_FALSE(parse_nvpmodel_mode("power mode = MAXN\n").has_value());
    EXPECT_FALSE(parse_nvpmodel_mode("").has_value());
}

}  // namespace
}  // namespace auto_battlebot
