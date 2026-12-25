#pragma once

#include <string>

#include "msg/camera_conversions.hpp"
#include "msg/enum_conversions.hpp"
#include "remote/protocol.hpp"

namespace auto_battlebot::commands {

inline msg::command::SetOpponentCount opponent_count(int count) {
    msg::command::SetOpponentCount out;
    out.set_count(count);
    return out;
}

inline msg::command::SetAutonomy autonomy(bool enabled) {
    msg::command::SetAutonomy out;
    out.set_enabled(enabled);
    return out;
}

inline msg::command::SetBehaviorMode behavior_mode(BehaviorMode mode) {
    msg::command::SetBehaviorMode out;
    out.set_mode(to_msg(mode));
    return out;
}

inline msg::command::SetAutoTracking auto_tracking(bool enabled) {
    msg::command::SetAutoTracking out;
    out.set_enabled(enabled);
    return out;
}

inline msg::command::SetManualTarget field_target(double x, double y) {
    msg::command::SetManualTarget out;
    out.mutable_field()->set_x(x);
    out.mutable_field()->set_y(y);
    return out;
}

inline msg::command::SetRecording recording(bool enabled) {
    msg::command::SetRecording out;
    out.set_enabled(enabled);
    return out;
}

inline msg::command::SelectProfile select_profile(const std::string& name) {
    msg::command::SelectProfile out;
    out.set_name(name);
    return out;
}

inline msg::command::SystemAction system_action(SystemAction action) {
    msg::command::SystemAction out;
    out.set_action(to_msg(action));
    return out;
}

inline msg::command::SetWifiAccess wifi_access(bool enabled) {
    msg::command::SetWifiAccess out;
    out.set_enabled(enabled);
    return out;
}

inline msg::command::SetCameraSettings camera_settings(const CameraSettings& settings) {
    msg::command::SetCameraSettings out;
    *out.mutable_settings() = to_msg(settings);
    return out;
}

inline msg::command::CameraProfile camera_profile(CameraProfileAction action,
                                                  const std::string& name) {
    msg::command::CameraProfile out;
    out.set_action(to_msg(action));
    out.set_name(name);
    return out;
}

}  // namespace auto_battlebot::commands
