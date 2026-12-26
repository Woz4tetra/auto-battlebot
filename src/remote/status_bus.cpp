#include "remote/status_bus.hpp"

#include "msg/proto_schema.hpp"

namespace auto_battlebot::remote {

StatusBus::StatusBus(std::shared_ptr<VizSink> sink, std::shared_ptr<McapRecorder> recorder) {
    std::size_t index = 0;
    for_each_status_message([&]<typename Message>(std::type_identity<Message>) {
        const msg::StatusTopic& topic = status_topic<Message>();
        Slot& slot = slots_[index++];
        slot.rate_hz = topic.rate_hz();
        slot.channel = std::make_unique<OutputChannel>(
            topic.name(), "protobuf", proto_schema<Message>(), topic.latch(), sink, recorder);
    });
}

CommandLog::CommandLog(std::shared_ptr<McapRecorder> recorder) {
    if (!recorder) return;
    std::size_t index = 0;
    for_each_command_message([&]<typename Command>(std::type_identity<Command>) {
        channels_[index++] =
            std::make_unique<OutputChannel>(std::string(command_topic<Command>()), "protobuf",
                                            proto_schema<Command>(), false, nullptr, recorder);
    });
}

void CommandLog::record(const RemoteCommand& command) {
    auto& channel = channels_[command.index()];
    if (!channel) return;
    std::visit([&](const auto& message) { channel->log_proto(message, mcap_log_time_ns()); },
               command);
}

}  // namespace auto_battlebot::remote
