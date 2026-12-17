#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <opencv2/core.hpp>
#include <string>

#include "diagnostics_logger/diagnostics_module_logger.hpp"
#include "mcap_recorder/mcap_recorder.hpp"
#include "publisher/output_channel.hpp"
#include "rgbd_camera/video_encoder.hpp"

namespace auto_battlebot {
class CameraVideoRecorder {
   public:
    CameraVideoRecorder(std::string owner, std::shared_ptr<McapRecorder> mcap_recorder,
                        bool recording_desired,
                        std::shared_ptr<DiagnosticsModuleLogger> diagnostics_logger,
                        VideoEncoder::BackendFactory encoder_factory = nullptr);
    ~CameraVideoRecorder();
    CameraVideoRecorder(const CameraVideoRecorder &) = delete;
    CameraVideoRecorder &operator=(const CameraVideoRecorder &) = delete;

    bool open(const VideoEncoderOptions &options);
    void stop();
    bool set_enabled(bool enabled);
    bool enabled() const { return encoder_.running(); }
    bool stalled() const { return encoder_.broken(); }

    int64_t submit(const cv::Mat &frame, uint64_t log_time_ns);
    void report_dropped_frames();

   private:
    bool start_encoder();

    std::string owner_;
    std::shared_ptr<McapRecorder> mcap_recorder_;
    std::shared_ptr<DiagnosticsModuleLogger> diagnostics_logger_;
    VideoEncoder::BackendFactory encoder_factory_;
    VideoEncoderOptions options_;
    std::atomic<bool> opened_{false};
    std::atomic<bool> recording_desired_;
    std::unique_ptr<OutputChannel> video_channel_;
    VideoEncoder encoder_;
    uint64_t reported_drops_ = 0;
};
}  // namespace auto_battlebot
