#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <thread>

#include "command_shaper/plant_command_shaper.hpp"
#include "control_loop/control_loop.hpp"
#include "control_loop/stepped_control_loop.hpp"
#include "diagnostics_logger/diagnostics_logger.hpp"
#include "field_filter/noop_field_filter.hpp"
#include "keypoint_model/noop_keypoint_model.hpp"
#include "navigation/noop_navigation.hpp"
#include "publisher/noop_publisher.hpp"
#include "rgbd_camera/noop_rgbd_camera.hpp"
#include "robot_filter/noop_robot_filter.hpp"
#include "runner.hpp"
#include "target_selector/noop_target.hpp"
#include "time/manual_clock.hpp"
#include "transmitter/noop_transmitter.hpp"

namespace auto_battlebot {
namespace {

using Clock = std::chrono::steady_clock;

constexpr auto kAttemptCost = std::chrono::milliseconds(150);
constexpr auto kTickBudget = std::chrono::milliseconds(20);
constexpr auto kBoardAbsentFor = std::chrono::milliseconds(700);
constexpr auto kLockDeadline = std::chrono::seconds(1);
constexpr auto kTickPeriod = std::chrono::milliseconds(5);

class SolidMaskModel : public MaskModelInterface {
   public:
    bool initialize() override { return true; }
    MaskStamped update(RgbImage image) override {
        MaskStamped mask;
        mask.header = image.header;
        mask.mask.mask = cv::Mat(4, 4, CV_8UC1, cv::Scalar(1));
        return mask;
    }
};

class SlowBoardFieldFilter : public NoopFieldFilter {
   public:
    std::shared_ptr<FieldDescriptionWithInlierPoints> compute_field(
        const CameraData &camera_data, [[maybe_unused]] const MaskStamped &field_mask) override {
        std::this_thread::sleep_for(kAttemptCost);
        ++attempts;
        auto description = std::make_shared<FieldDescriptionWithInlierPoints>();
        if (board_visible.load()) {
            description->header.stamp = camera_data.rgb.header.stamp;
            description->header.frame_id = FrameId::CAMERA_WORLD;
            description->child_frame_id = FrameId::FIELD;
        }
        return description;
    }

    std::atomic<bool> board_visible{false};
    std::atomic<int> attempts{0};
};

class RunnerFieldInitTest : public ::testing::Test {
   protected:
    void SetUp() override {
        if (!DiagnosticsLogger::is_initialized()) DiagnosticsLogger::initialize({});
    }

    std::unique_ptr<Runner> make_runner(double max_loop_rate_hz) {
        const JigPlantParams plant{.k_fwd = 1.0, .k_rev = 1.0, .k_ang = 1.0};
        auto loop = std::make_shared<ControlLoop>(
            std::make_shared<NoopRobotFilter>(), std::make_shared<NoopTarget>(),
            std::make_shared<NoopNavigation>(), std::make_shared<PlantCommandShaper>(plant, 1.0),
            std::make_shared<NoopTransmitter>(), std::make_shared<ManualClock>(), nullptr);
        RunnerConfiguration config;
        config.max_loop_rate_hz = max_loop_rate_hz;
        RunnerRemote remote;
        commands_ = remote.commands;
        return std::make_unique<Runner>(
            config, std::make_shared<NoopRgbdCamera>(),
            std::make_shared<HealthLogger>(HealthConfiguration{}),
            std::make_shared<SolidMaskModel>(), field_filter_,
            std::make_shared<NoopKeypointModel>(),
            std::make_shared<KeypointHeightGate>(KeypointHeightGateConfiguration{}),
            std::make_shared<SteppedControlLoop>(loop, 0.0), std::make_shared<NoopPublisher>(),
            [](SystemAction) {}, nullptr, nullptr, nullptr, std::move(remote));
    }

    static Clock::duration timed_tick(Runner &runner) {
        const auto start = Clock::now();
        EXPECT_TRUE(runner.tick());
        return Clock::now() - start;
    }

    std::shared_ptr<SlowBoardFieldFilter> field_filter_ = std::make_shared<SlowBoardFieldFilter>();
    std::shared_ptr<remote::CommandQueue> commands_;
};

TEST_F(RunnerFieldInitTest, PacedTicksStayUnderBudgetWhileInitRetries) {
    auto runner = make_runner(60.0);
    commands_->post(msg::command::ReinitField{});

    Clock::duration worst{};
    const auto absent_until = Clock::now() + kBoardAbsentFor;
    while (Clock::now() < absent_until) {
        worst = std::max(worst, timed_tick(*runner));
        std::this_thread::sleep_for(kTickPeriod);
    }
    EXPECT_LT(worst, kTickBudget);
    EXPECT_GE(field_filter_->attempts.load(), 2);
    EXPECT_FALSE(runner->system_status().initialized());

    field_filter_->board_visible = true;
    const auto visible_at = Clock::now();
    while (!runner->system_status().initialized() && Clock::now() - visible_at < kLockDeadline) {
        worst = std::max(worst, timed_tick(*runner));
        std::this_thread::sleep_for(kTickPeriod);
    }
    EXPECT_TRUE(runner->system_status().initialized());
    EXPECT_LT(worst, kTickBudget);
}

TEST_F(RunnerFieldInitTest, ReinitDropsTheAttemptAlreadyInFlight) {
    field_filter_->board_visible = true;
    auto runner = make_runner(60.0);
    commands_->post(msg::command::ReinitField{});
    timed_tick(*runner);
    commands_->post(msg::command::ReinitField{});
    timed_tick(*runner);

    while (field_filter_->attempts.load() < 1) std::this_thread::sleep_for(kTickPeriod);
    timed_tick(*runner);
    EXPECT_FALSE(runner->system_status().initialized());

    const auto start = Clock::now();
    while (!runner->system_status().initialized() && Clock::now() - start < kLockDeadline) {
        timed_tick(*runner);
        std::this_thread::sleep_for(kTickPeriod);
    }
    EXPECT_TRUE(runner->system_status().initialized());
    EXPECT_EQ(field_filter_->attempts.load(), 2);
}

TEST_F(RunnerFieldInitTest, UnpacedRunnerLocksInTheTickThatAttempts) {
    field_filter_->board_visible = true;
    auto runner = make_runner(0.0);
    commands_->post(msg::command::ReinitField{});
    EXPECT_TRUE(runner->tick());
    EXPECT_TRUE(runner->system_status().initialized());
    EXPECT_EQ(field_filter_->attempts.load(), 1);
}

}  // namespace
}  // namespace auto_battlebot
