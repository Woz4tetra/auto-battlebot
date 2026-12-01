#pragma once

#include <chrono>

namespace auto_battlebot {
class LoopPacer {
   public:
    using Clock = std::chrono::steady_clock;

    struct Slot {
        Clock::time_point start_at;
        Clock::duration overrun;
    };

    LoopPacer(Clock::duration period, Clock::time_point first_tick)
        : period_(period), next_tick_(first_tick) {}

    Slot next(Clock::time_point now) {
        Slot slot{next_tick_, Clock::duration::zero()};
        if (now > next_tick_) slot = {now, now - next_tick_};
        next_tick_ = slot.start_at + period_;
        return slot;
    }

   private:
    Clock::duration period_;
    Clock::time_point next_tick_;
};

}  // namespace auto_battlebot
