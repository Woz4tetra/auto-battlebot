#pragma once

#include <foxglove/schemas.hpp>

#include "auto_battlebot/msg/recording.pb.h"
#include "data_structures/detection.hpp"

namespace auto_battlebot {
namespace foxglove_adapters {

msg::Detections to_detections(const DetectionsStamped &detections);

foxglove::schemas::ImageAnnotations to_image_annotations(const DetectionsStamped &detections);

}  // namespace foxglove_adapters
}  // namespace auto_battlebot
