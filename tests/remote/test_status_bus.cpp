#include <gtest/gtest.h>

#include <chrono>
#include <thread>
#include <tuple>

#include "remote/status_bus.hpp"

namespace auto_battlebot::remote {
namespace {

TEST(StatusBusTest, ThrottlesInsideTheRateWindow) {
    StatusBus bus(nullptr, nullptr);
    msg::status::System message;
    EXPECT_TRUE(bus.publish(message));
    EXPECT_FALSE(bus.publish(message));
    const auto system_status_period =
        std::chrono::duration<double>(1.0 / status_topic<msg::status::System>().rate_hz());
    std::this_thread::sleep_for(system_status_period + std::chrono::milliseconds(10));
    EXPECT_TRUE(bus.publish(message));
}

TEST(StatusBusTest, UnthrottledTopicPublishesEveryCall) {
    StatusBus bus(nullptr, nullptr);
    msg::status::CommandAck ack;
    EXPECT_TRUE(bus.publish(ack));
    EXPECT_TRUE(bus.publish(ack));
}

TEST(StatusBusTest, LatchedTopicsAdvertiseLatched) {
    EXPECT_TRUE(status_topic<msg::status::App>().latch());
    EXPECT_TRUE(status_topic<msg::status::Network>().latch());
    EXPECT_FALSE(status_topic<msg::status::System>().latch());
}

}  // namespace
}  // namespace auto_battlebot::remote
