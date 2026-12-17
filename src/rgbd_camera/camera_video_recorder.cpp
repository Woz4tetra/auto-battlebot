#include "rgbd_camera/camera_video_recorder.hpp"

#include <spdlog/spdlog.h>

#include <foxglove/schemas.hpp>
#include <utility>

#include "foxglove_adapters/common.hpp"

namespace auto_battlebot {
namespace {
constexpr const char *kVideoTopic = "/camera/video";
}

CameraVideoRecorder::CameraVideoRecorder(
    std::string owner, std::shared_ptr<McapRecorder> mcap_recorder, bool recording_desired,
    std::shared_ptr<DiagnosticsModuleLogger> diagnostics_logger,
    VideoEncoder::BackendFactory encoder_factory)
    : owner_(std::move(owner)),
      mcap_recorder_(std::move(mcap_recorder)),
      diagnostics_logger_(std::move(diagnostics_logger)),
      encoder_factory_(std::move(encoder_factory)),
      recording_desired_(recording_desired) {}

CameraVideoRecorder::~CameraVideoRecorder() { stop(); }

bool CameraVideoRecorder::open(const VideoEncoderOptions &options) {
    options_ = options;
    if (mcap_recorder_ && recording_desired_.load() && !start_encoder()) {
        return false;
    }
    opened_.store(true);
    return true;
}

void CameraVideoRecorder::stop() { encoder_.stop(); }

bool CameraVideoRecorder::start_encoder() {
    video_channel_ = std::make_unique<OutputChannel>(
        kVideoTopic, "protobuf", VizSchema::from_sdk(foxglove::schemas::CompressedVideo::schema()),
        false, nullptr, mcap_recorder_);
    if (!encoder_.start(
            options_,
            [this](const std::byte *data, size_t len, uint64_t log_time_ns, bool) {
                foxglove::schemas::CompressedVideo message;
                message.timestamp =
                    foxglove_adapters::to_timestamp(static_cast<double>(log_time_ns) * 1e-9);
                message.frame_id = "camera";
                message.format = "h264";
                message.data.assign(data, data + len);
                video_channel_->log_message(message, log_time_ns);
            },
            encoder_factory_)) {
        video_channel_.reset();
        return false;
    }
    return true;
}

bool CameraVideoRecorder::set_enabled(bool enabled) {
    recording_desired_.store(enabled);
    if (!opened_.load()) {
        return true;
    }
    if (!enabled) {
        encoder_.stop();
        return true;
    }
    if (encoder_.running()) {
        return true;
    }
    if (!mcap_recorder_ || !start_encoder()) {
        spdlog::error("[{}] Recording toggled on but no H.264 encoder opened", owner_);
        return false;
    }
    return true;
}

int64_t CameraVideoRecorder::submit(const cv::Mat &frame, uint64_t log_time_ns) {
    return encoder_.submit(frame, log_time_ns);
}

void CameraVideoRecorder::report_dropped_frames() {
    const uint64_t drops = encoder_.dropped_frames();
    if (drops == reported_drops_) {
        return;
    }
    spdlog::warn("[{}] Encoder has dropped {} frame(s); it is behind the capture", owner_, drops);
    if (diagnostics_logger_) {
        diagnostics_logger_->log(DiagnosticLevel::WARN, "video_encoder",
                                 {{"dropped_frames", std::to_string(drops)}});
    }
    reported_drops_ = drops;
}
}  // namespace auto_battlebot
