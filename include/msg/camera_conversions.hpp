#pragma once

#include <optional>

#include "auto_battlebot/msg/camera.pb.h"
#include "rgbd_camera/camera_settings.hpp"

namespace auto_battlebot {

msg::CameraSettings to_msg(const CameraSettings& settings);
msg::CameraSettingLimits to_msg(const CameraSettingLimits& limits);
std::optional<CameraSettings> from_msg(const msg::CameraSettings& message);

}  // namespace auto_battlebot
