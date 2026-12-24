#pragma once

#include <array>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <tuple>

#include "mcap_recorder/mcap_recorder.hpp"
#include "publisher/output_channel.hpp"
#include "remote/protocol.hpp"
#include "viz/viz_sink.hpp"

namespace auto_battlebot::remote {

class StatusBus {
   public:
    StatusBus(std::shared_ptr<VizSink> sink, std::shared_ptr<McapRecorder> recorder);

    template <typename Message>
    bool publish(const Message& message) {
        std::lock_guard<std::mutex> lock(mutex_);
        Slot& slot = slots_[message_index<Message>()];
        const auto now = std::chrono::steady_clock::now();
        if (slot.rate_hz > 0.0 && slot.published_once &&
            now - slot.last_publish < std::chrono::duration<double>(1.0 / slot.rate_hz)) {
            return false;
        }
        slot.last_publish = now;
        slot.published_once = true;
        slot.channel->log_proto(message, mcap_log_time_ns());
        return true;
    }

   private:
    struct Slot {
        std::unique_ptr<OutputChannel> channel;
        double rate_hz = 0.0;
        std::chrono::steady_clock::time_point last_publish{};
        bool published_once = false;
    };

    template <typename Message, std::size_t I = 0>
    static constexpr std::size_t message_index() {
        static_assert(I < std::tuple_size_v<StatusMessages>,
                      "message type is not in remote::StatusMessages");
        if constexpr (std::is_same_v<std::tuple_element_t<I, StatusMessages>, Message>) {
            return I;
        } else {
            return message_index<Message, I + 1>();
        }
    }

    std::mutex mutex_;
    std::array<Slot, std::tuple_size_v<StatusMessages>> slots_;
};

class CommandLog {
   public:
    explicit CommandLog(std::shared_ptr<McapRecorder> recorder);
    void record(const RemoteCommand& command);

   private:
    std::array<std::unique_ptr<OutputChannel>, std::variant_size_v<RemoteCommand>> channels_;
};

}  // namespace auto_battlebot::remote
