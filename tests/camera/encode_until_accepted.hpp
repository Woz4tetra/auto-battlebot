#pragma once

#include <chrono>
#include <cstdint>
#include <opencv2/core.hpp>
#include <thread>

#include "rgbd_camera/h264_backend.hpp"

namespace auto_battlebot {

inline bool encode_until_accepted(H264Backend &backend, const cv::Mat &frame, int64_t pts,
                                  bool force_keyframe, std::chrono::milliseconds give_up_after) {
    const auto deadline = std::chrono::steady_clock::now() + give_up_after;
    while (!backend.encode(frame.clone(), pts, force_keyframe)) {
        if (std::chrono::steady_clock::now() >= deadline) return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return true;
}

}  // namespace auto_battlebot
