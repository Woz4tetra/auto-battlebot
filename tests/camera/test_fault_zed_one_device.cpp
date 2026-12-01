#ifdef BUILD_WITH_ZED
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <string>

#include "rgbd_camera/fault_zed_one_device.hpp"

namespace auto_battlebot {
namespace {

struct Calls {
    std::atomic<int> opens{0};
    std::atomic<int> grabs{0};
};

class CountingDevice : public ZedOneDevice {
   public:
    explicit CountingDevice(Calls &calls) : calls_(calls) {}
    sl::ERROR_CODE open(const sl::InitParametersOne &) override {
        calls_.opens++;
        return sl::ERROR_CODE::SUCCESS;
    }
    sl::ERROR_CODE grab() override {
        calls_.grabs++;
        return sl::ERROR_CODE::SUCCESS;
    }

   private:
    Calls &calls_;
};

ZedOneFaults parse(const std::map<std::string, std::string> &env) {
    return ZedOneFaults::parse([&env](const char *name) -> const char * {
        auto it = env.find(name);
        return it == env.end() ? nullptr : it->second.c_str();
    });
}

TEST(FaultZedOneDeviceTest, NoVariablesMeansNoFaults) {
    const ZedOneFaults faults = parse({});
    EXPECT_FALSE(faults.any());
    EXPECT_FALSE(faults.wraps_device());
}

TEST(FaultZedOneDeviceTest, NoNudgeAloneDoesNotWrapTheDevice) {
    const ZedOneFaults faults = parse({{"AB_ZED_ONE_NO_NUDGE", "1"}});
    EXPECT_TRUE(faults.no_nudge);
    EXPECT_TRUE(faults.any());
    EXPECT_FALSE(faults.wraps_device());
}

TEST(FaultZedOneDeviceTest, FailsTheFirstOpensThenPassesThrough) {
    Calls calls;
    FaultZedOneDevice device(std::make_unique<CountingDevice>(calls),
                             parse({{"AB_ZED_ONE_OPEN_FAILS", "2"}}));
    const sl::InitParametersOne params;
    EXPECT_EQ(device.open(params), sl::ERROR_CODE::CAMERA_NOT_DETECTED);
    EXPECT_EQ(device.open(params), sl::ERROR_CODE::CAMERA_NOT_DETECTED);
    EXPECT_EQ(calls.opens.load(), 0);
    EXPECT_EQ(device.open(params), sl::ERROR_CODE::SUCCESS);
    EXPECT_EQ(calls.opens.load(), 1);
}

TEST(FaultZedOneDeviceTest, OpenHangDelaysTheOpen) {
    Calls calls;
    FaultZedOneDevice device(std::make_unique<CountingDevice>(calls),
                             parse({{"AB_ZED_ONE_OPEN_HANG_S", "0.2"}}));
    const auto start = std::chrono::steady_clock::now();
    EXPECT_EQ(device.open(sl::InitParametersOne{}), sl::ERROR_CODE::SUCCESS);
    EXPECT_GE(std::chrono::steady_clock::now() - start, std::chrono::milliseconds(200));
}

TEST(FaultZedOneDeviceTest, GrabHangsOnceAfterTheGivenFrameCount) {
    Calls calls;
    FaultZedOneDevice device(
        std::make_unique<CountingDevice>(calls),
        parse({{"AB_ZED_ONE_GRAB_HANG_AFTER", "2"}, {"AB_ZED_ONE_GRAB_HANG_S", "0.2"}}));
    auto timed_grab = [&device] {
        const auto start = std::chrono::steady_clock::now();
        device.grab();
        return std::chrono::steady_clock::now() - start;
    };
    EXPECT_LT(timed_grab(), std::chrono::milliseconds(100));
    EXPECT_LT(timed_grab(), std::chrono::milliseconds(100));
    EXPECT_GE(timed_grab(), std::chrono::milliseconds(200));
    EXPECT_LT(timed_grab(), std::chrono::milliseconds(100));
    EXPECT_EQ(calls.grabs.load(), 4);
}

}  // namespace
}  // namespace auto_battlebot
#endif
