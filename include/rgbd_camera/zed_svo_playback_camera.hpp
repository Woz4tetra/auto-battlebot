#pragma once

#include <atomic>
#include <string>

#include "diagnostics_logger/diagnostics_logger.hpp"
#include "rgbd_camera/config.hpp"
#include "rgbd_camera/rgbd_camera_interface.hpp"
#include "rgbd_camera/zed_device.hpp"

namespace auto_battlebot {

class ZedSvoPlaybackCamera : public RgbdCameraInterface {
   public:
    explicit ZedSvoPlaybackCamera(
        const ZedSvoPlaybackCameraConfiguration &config,
        std::unique_ptr<ZedDevice> device = std::make_unique<ZedDevice>());
    ~ZedSvoPlaybackCamera() override;

    bool initialize() override;
    void cancel_initialize() override;
    bool get(CameraData &data) override;
    bool should_close() override { return should_close_; }

    bool set_recording_enabled(bool enabled) override;
    bool is_recording_enabled() const override { return false; }

   private:
    bool grab_up_to_start_frame(ZedDevice::GrabStatus (ZedDevice::*grab)());

    std::unique_ptr<ZedDevice> device_;
    CameraData latest_data_;
    std::string svo_path_;
    int svo_start_frame_ = 0;
    int svo_max_frames_ = 0;
    bool svo_decode_to_start_ = false;
    int svo_seek_lead_in_frames_ = 0;
    int frames_delivered_ = 0;
    bool lead_in_pending_ = false;

    std::atomic<bool> cancel_open_{false};
    std::atomic<bool> is_initialized_{false};
    std::atomic<bool> should_close_{false};

    bool rebase_stamps_ = true;
    bool stamp_offset_initialized_ = false;
    double stamp_offset_s_ = 0.0;

    std::shared_ptr<DiagnosticsModuleLogger> diagnostics_logger_;
};

}  // namespace auto_battlebot
