#pragma once

#include <map>
#include <vector>

#include "data_structures/velocity.hpp"
#include "enums/frame_id.hpp"

namespace auto_battlebot {

struct YawRateSample {
    double age_s = 0.0;
    double ccw_radps = 0.0;
};

struct CommandFeedback {
    std::map<FrameId, StickCommand> stick_commands = std::map<FrameId, StickCommand>();
    std::vector<YawRateSample> yaw_rate_samples = std::vector<YawRateSample>();
};

}  // namespace auto_battlebot
