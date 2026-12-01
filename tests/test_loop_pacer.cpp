#include <gtest/gtest.h>

#include "time/loop_pacer.hpp"

using namespace auto_battlebot;
using std::chrono::milliseconds;

namespace {
LoopPacer::Clock::time_point at_ms(int ms) {
    return LoopPacer::Clock::time_point(milliseconds(ms));
}
}  // namespace

TEST(LoopPacerTest, ShortTicksHoldThePeriodWithNoOverrun) {
    LoopPacer pacer(milliseconds(16), at_ms(0));
    int now = 0;
    for (int i = 0; i < 100; ++i) {
        const LoopPacer::Slot slot = pacer.next(at_ms(now));
        EXPECT_EQ(slot.start_at, at_ms(16 * i));
        EXPECT_EQ(slot.overrun, LoopPacer::Clock::duration::zero());
        now = 16 * i + 5 + (i % 7);
    }
}

TEST(LoopPacerTest, LongTickReportsOverrunOnceAndRestartsTheSchedule) {
    LoopPacer pacer(milliseconds(16), at_ms(0));
    pacer.next(at_ms(0));
    const LoopPacer::Slot late = pacer.next(at_ms(25));
    EXPECT_EQ(late.start_at, at_ms(25));
    EXPECT_EQ(late.overrun, milliseconds(9));
    const LoopPacer::Slot after = pacer.next(at_ms(30));
    EXPECT_EQ(after.start_at, at_ms(41));
    EXPECT_EQ(after.overrun, LoopPacer::Clock::duration::zero());
}
