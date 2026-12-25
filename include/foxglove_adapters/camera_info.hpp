#pragma once

#include <foxglove/schemas.hpp>
#include <optional>
#include <string_view>

#include "auto_battlebot/msg/recording.pb.h"
#include "data_structures/camera.hpp"

namespace auto_battlebot {
namespace foxglove_adapters {

foxglove::schemas::CameraCalibration to_camera_calibration(const CameraInfo &camera_info);

msg::FrameMeta to_frame_meta(const FrameIdentity &identity);

std::optional<msg::FrameMeta> decode_frame_meta(std::string_view message_encoding,
                                                std::string_view payload);

}  // namespace foxglove_adapters
}  // namespace auto_battlebot
