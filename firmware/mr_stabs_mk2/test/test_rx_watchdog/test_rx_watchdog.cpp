#include <gtest/gtest.h>
#include <rx_watchdog.h>

using espnow_protocol::RxRecovery;
using espnow_protocol::RxWatchdog;

namespace {

const uint32_t SILENCE_MS = 1000;
const uint32_t MIN_ACKED = 20;

struct Link {
    RxWatchdog watchdog;
    uint32_t now_ms = 5000;
    uint32_t acked = 700;

    void receive() {
        watchdog.on_frame(now_ms);
        EXPECT_EQ(watchdog.poll(now_ms, acked, false), RxRecovery::NONE);
    }

    RxRecovery stay_silent(uint32_t acks, bool armed) {
        now_ms += SILENCE_MS;
        acked += acks;
        return watchdog.poll(now_ms, acked, armed);
    }
};

TEST(RxWatchdogTest, IdleBeforeTheFirstFrame) {
    Link link;
    EXPECT_EQ(link.stay_silent(100, false), RxRecovery::NONE);
}

TEST(RxWatchdogTest, IdleWhileFramesArrive) {
    Link link;
    for (int i = 0; i < 1000; i++) {
        link.receive();
        link.now_ms += 10;
        link.acked++;
        EXPECT_EQ(link.watchdog.poll(link.now_ms, link.acked, false), RxRecovery::NONE);
    }
}

TEST(RxWatchdogTest, IdleWhenTheDongleIsGone) {
    Link link;
    link.receive();
    for (int i = 0; i < 60; i++) EXPECT_EQ(link.stay_silent(0, false), RxRecovery::NONE);
}

TEST(RxWatchdogTest, WaitsForTheFullSilence) {
    Link link;
    link.receive();
    EXPECT_EQ(link.watchdog.poll(link.now_ms + SILENCE_MS - 1, link.acked + 95, false),
              RxRecovery::NONE);
    EXPECT_EQ(link.watchdog.poll(link.now_ms + SILENCE_MS, link.acked + 95, false),
              RxRecovery::RESTART_ESPNOW);
}

TEST(RxWatchdogTest, EscalatesToARebootWhenDisarmed) {
    Link link;
    link.receive();
    EXPECT_EQ(link.stay_silent(MIN_ACKED, false), RxRecovery::RESTART_ESPNOW);
    EXPECT_EQ(link.watchdog.poll(link.now_ms, link.acked, false), RxRecovery::NONE);
    EXPECT_EQ(link.stay_silent(MIN_ACKED, false), RxRecovery::RESTART_WIFI);
    EXPECT_EQ(link.stay_silent(MIN_ACKED, false), RxRecovery::REBOOT);
    EXPECT_EQ(link.watchdog.recoveries(), 3u);
}

TEST(RxWatchdogTest, NeverRebootsWhileArmed) {
    Link link;
    link.receive();
    EXPECT_EQ(link.stay_silent(MIN_ACKED, true), RxRecovery::RESTART_ESPNOW);
    EXPECT_EQ(link.stay_silent(MIN_ACKED, true), RxRecovery::RESTART_WIFI);
    EXPECT_EQ(link.stay_silent(MIN_ACKED, true), RxRecovery::RESTART_ESPNOW);
    EXPECT_EQ(link.stay_silent(MIN_ACKED, true), RxRecovery::RESTART_WIFI);
}

TEST(RxWatchdogTest, AFrameStartsTheLadderOver) {
    Link link;
    link.receive();
    EXPECT_EQ(link.stay_silent(MIN_ACKED, false), RxRecovery::RESTART_ESPNOW);
    link.receive();
    EXPECT_EQ(link.stay_silent(MIN_ACKED, false), RxRecovery::RESTART_ESPNOW);
}

TEST(RxWatchdogTest, SurvivesMillisWrap) {
    Link link;
    link.now_ms = UINT32_MAX - 100;
    link.receive();
    EXPECT_EQ(link.stay_silent(MIN_ACKED, false), RxRecovery::RESTART_ESPNOW);
}

}  // namespace

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
