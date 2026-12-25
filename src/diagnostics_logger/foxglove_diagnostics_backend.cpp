#include "diagnostics_logger/foxglove_diagnostics_backend.hpp"

#include <type_traits>
#include <variant>

#include "msg/proto_schema.hpp"

namespace auto_battlebot {

namespace {

constexpr size_t kArenaBlockBytes = 256 * 1024;

google::protobuf::ArenaOptions arena_options(std::vector<char> &block) {
    google::protobuf::ArenaOptions options;
    options.initial_block = block.data();
    options.initial_block_size = block.size();
    return options;
}

msg::DiagnosticLevel to_msg(DiagnosticLevel level) {
    switch (level) {
        case DiagnosticLevel::OK:
            return msg::DIAGNOSTIC_LEVEL_OK;
        case DiagnosticLevel::WARN:
            return msg::DIAGNOSTIC_LEVEL_WARN;
        case DiagnosticLevel::ERROR:
            return msg::DIAGNOSTIC_LEVEL_ERROR;
        case DiagnosticLevel::STALE:
            return msg::DIAGNOSTIC_LEVEL_STALE;
    }
    return msg::DIAGNOSTIC_LEVEL_UNSPECIFIED;
}

void set_value(const DiagnosticScalar &scalar, msg::DiagnosticValue &value) {
    std::visit(
        [&value](const auto &arg) {
            using T = std::decay_t<decltype(arg)>;
            if constexpr (std::is_same_v<T, std::string>) {
                value.set_text(arg);
            } else if constexpr (std::is_same_v<T, double>) {
                value.set_number(arg);
            } else {
                value.set_integer(arg);
            }
        },
        scalar);
}

}  // namespace

FoxgloveDiagnosticsBackend::FoxgloveDiagnosticsBackend(std::shared_ptr<VizSink> sink,
                                                       std::shared_ptr<McapRecorder> mcap_recorder)
    : sink_(std::move(sink)),
      mcap_recorder_(std::move(mcap_recorder)),
      arena_block_(kArenaBlockBytes),
      arena_(arena_options(arena_block_)) {}

OutputChannel &FoxgloveDiagnosticsBackend::channel_for(const std::string &module) {
    auto it = channels_.find(module);
    if (it == channels_.end()) {
        it = channels_
                 .emplace(module,
                          std::make_unique<OutputChannel>("/diagnostics/" + module, "protobuf",
                                                          proto_schema<msg::Diagnostics>(), false,
                                                          sink_, mcap_recorder_))
                 .first;
    }
    return *it->second;
}

void FoxgloveDiagnosticsBackend::receive(const std::vector<DiagnosticStatusSnapshot> &snapshots) {
    if (snapshots.empty()) return;
    std::map<std::string, std::vector<const DiagnosticStatusSnapshot *>> by_module;
    for (const auto &snap : snapshots) by_module[snap.name].push_back(&snap);

    const uint64_t log_time = mcap_log_time_ns();
    for (const auto &[module, module_snapshots] : by_module) {
        auto *message = google::protobuf::Arena::Create<msg::Diagnostics>(&arena_);
        to_diagnostics_msg(module, module_snapshots, *message);
        channel_for(module).log_proto(*message, log_time);
        arena_.Reset();
    }
}

void to_diagnostics_msg(const std::string &module,
                        const std::vector<const DiagnosticStatusSnapshot *> &snapshots,
                        msg::Diagnostics &message) {
    auto &sections = *message.mutable_sections();
    for (const auto *snap : snapshots) {
        auto &section = sections[snap->subsection.empty() ? module : snap->subsection];
        section.set_level(to_msg(snap->level));
        section.set_message(snap->message);
        section.set_age_ms(snap->ms_since_last_logged);
        section.set_held(snap->is_repeat_of_earlier_message);
        auto &values = *section.mutable_values();
        for (const auto &[key, scalar] : snap->values) set_value(scalar, values[key]);
    }
}

}  // namespace auto_battlebot
