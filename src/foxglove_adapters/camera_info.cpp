#include "foxglove_adapters/camera_info.hpp"

#include <cstdint>
#include <string>

#include "foxglove_adapters/common.hpp"

namespace auto_battlebot {
namespace foxglove_adapters {
namespace {

bool frame_meta_number(std::string_view json, std::string_view key, int64_t &out) {
    const size_t start = json.find(key);
    if (start == std::string_view::npos) {
        return false;
    }
    size_t i = start + key.size();
    if (i < json.size() && json[i] == '"') {
        ++i;
    }
    bool negative = false;
    if (i < json.size() && json[i] == '-') {
        negative = true;
        ++i;
    }
    int64_t value = 0;
    size_t digits = 0;
    for (; i < json.size() && json[i] >= '0' && json[i] <= '9'; ++i, ++digits) {
        value = value * 10 + (json[i] - '0');
    }
    if (digits == 0) {
        return false;
    }
    out = negative ? -value : value;
    return true;
}

std::optional<msg::FrameMeta> frame_meta_from_json(std::string_view json) {
    int64_t ordinal = -1;
    int64_t stamp = 0;
    if (!frame_meta_number(json, "\"video_frame_index\":", ordinal) ||
        !frame_meta_number(json, "\"image_stamp_ns\":", stamp)) {
        return std::nullopt;
    }
    msg::FrameMeta meta;
    meta.set_image_stamp_ns(static_cast<uint64_t>(stamp));
    meta.set_video_frame_index(ordinal);
    return meta;
}

}  // namespace

foxglove::schemas::CameraCalibration to_camera_calibration(const CameraInfo &camera_info) {
    foxglove::schemas::CameraCalibration calibration;
    calibration.timestamp = to_timestamp(camera_info.header.stamp);
    calibration.frame_id = frame_id_string(camera_info.header.frame_id);
    calibration.width = static_cast<uint32_t>(camera_info.width);
    calibration.height = static_cast<uint32_t>(camera_info.height);

    calibration.k.fill(0.0);
    if (camera_info.intrinsics.rows == 3 && camera_info.intrinsics.cols == 3) {
        for (int i = 0; i < 9; ++i) {
            calibration.k[i] = camera_info.intrinsics.at<double>(i / 3, i % 3);
        }
    }

    if (!camera_info.distortion.empty()) {
        calibration.d.resize(camera_info.distortion.total());
        for (size_t i = 0; i < camera_info.distortion.total(); ++i) {
            calibration.d[i] = camera_info.distortion.at<double>(static_cast<int>(i));
        }
        calibration.distortion_model = "plumb_bob";
    }

    for (int i = 0; i < 9; ++i) calibration.r[i] = (i % 4 == 0) ? 1.0 : 0.0;

    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
            calibration.p[row * 4 + col] = calibration.k[row * 3 + col];
        }
        calibration.p[row * 4 + 3] = 0.0;
    }
    return calibration;
}

msg::FrameMeta to_frame_meta(const FrameIdentity &identity) {
    msg::FrameMeta meta;
    meta.set_image_stamp_ns(identity.image_stamp_ns);
    meta.set_video_frame_index(identity.video_frame_index);
    return meta;
}

std::optional<msg::FrameMeta> decode_frame_meta(std::string_view message_encoding,
                                                std::string_view payload) {
    if (message_encoding == "json") return frame_meta_from_json(payload);
    if (message_encoding != "protobuf") return std::nullopt;
    msg::FrameMeta meta;
    if (!meta.ParseFromString(payload)) return std::nullopt;
    return meta;
}

}  // namespace foxglove_adapters
}  // namespace auto_battlebot
