#pragma once

#include <stdint.h>

namespace espnow_protocol {

enum class RxRecovery : uint8_t { NONE, RESTART_ESPNOW, RESTART_WIFI, REBOOT };

struct RxWatchdogConfig {
    uint32_t silence_ms = 1000;
    uint32_t min_acked_sends = 20;
};

class RxWatchdog {
   public:
    explicit RxWatchdog(RxWatchdogConfig config = RxWatchdogConfig()) : config_(config) {}

    void on_frame(uint32_t now_ms) {
        heard_ = true;
        window_start_ms_ = now_ms;
        window_needs_ack_count_ = true;
        next_ = RxRecovery::RESTART_ESPNOW;
    }

    RxRecovery poll(uint32_t now_ms, uint32_t acked_sends, bool armed) {
        if (!heard_) return RxRecovery::NONE;
        if (window_needs_ack_count_) {
            window_needs_ack_count_ = false;
            window_start_acked_ = acked_sends;
        }
        if (now_ms - window_start_ms_ < config_.silence_ms) return RxRecovery::NONE;
        if (acked_sends - window_start_acked_ < config_.min_acked_sends) return RxRecovery::NONE;

        window_start_ms_ = now_ms;
        window_start_acked_ = acked_sends;
        const RxRecovery action =
            next_ == RxRecovery::REBOOT && armed ? RxRecovery::RESTART_ESPNOW : next_;
        next_ = after(action);
        recoveries_++;
        return action;
    }

    uint32_t recoveries() const { return recoveries_; }

   private:
    static RxRecovery after(RxRecovery action) {
        return action == RxRecovery::RESTART_ESPNOW ? RxRecovery::RESTART_WIFI : RxRecovery::REBOOT;
    }

    RxWatchdogConfig config_;
    bool heard_ = false;
    bool window_needs_ack_count_ = false;
    uint32_t window_start_ms_ = 0;
    uint32_t window_start_acked_ = 0;
    uint32_t recoveries_ = 0;
    RxRecovery next_ = RxRecovery::RESTART_ESPNOW;
};

}  // namespace espnow_protocol
