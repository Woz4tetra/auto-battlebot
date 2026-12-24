#pragma once

#include <string_view>
#include <tuple>
#include <type_traits>
#include <variant>

#include "auto_battlebot/msg/command/command.pb.h"
#include "auto_battlebot/msg/status/status.pb.h"
#include "auto_battlebot/msg/topic.pb.h"

namespace auto_battlebot::remote {

using StatusMessages =
    std::tuple<msg::status::System, msg::status::App, msg::status::ResolvedConfig,
               msg::status::Sticks, msg::status::Tracks, msg::status::CommandAck,
               msg::status::Network, msg::status::Battery, msg::status::CameraSettings>;

using RemoteCommand = std::variant<
    msg::command::ReinitField, msg::command::SetOpponentCount, msg::command::SetAutonomy,
    msg::command::SetBehaviorMode, msg::command::SetAutoTracking, msg::command::SetManualTarget,
    msg::command::SetRecording, msg::command::SelectProfile, msg::command::SystemAction,
    msg::command::SetWifiAccess, msg::command::SetCameraSettings, msg::command::CameraProfile>;

template <typename Message>
const msg::StatusTopic& status_topic() {
    return Message::descriptor()->options().GetExtension(msg::status_topic);
}

template <typename Message>
std::string_view command_topic() {
    return Message::descriptor()->options().GetExtension(msg::command_topic).name();
}

inline std::string_view command_topic_of(const RemoteCommand& command) {
    return std::visit(
        [](const auto& message) { return command_topic<std::remove_cvref_t<decltype(message)>>(); },
        command);
}

namespace detail {

template <template <typename...> typename List, typename... Messages, typename F>
void for_each_type(std::type_identity<List<Messages...>>, F&& f) {
    (f(std::type_identity<Messages>{}), ...);
}

}  // namespace detail

template <typename F>
void for_each_status_message(F&& f) {
    detail::for_each_type(std::type_identity<StatusMessages>{}, f);
}

template <typename F>
void for_each_command_message(F&& f) {
    detail::for_each_type(std::type_identity<RemoteCommand>{}, f);
}

template <typename... Fs>
struct overloaded : Fs... {
    using Fs::operator()...;
};

}  // namespace auto_battlebot::remote
