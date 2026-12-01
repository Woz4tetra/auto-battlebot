#pragma once

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <thread>

#include "rgbd_camera/zed_one_device.hpp"

namespace auto_battlebot {

struct ZedOneFaults {
    int open_fails = 0;
    double open_hang_s = 0.0;
    int grab_hang_after = -1;
    double grab_hang_s = 0.0;
    bool no_nudge = false;

    bool wraps_device() const {
        return open_fails > 0 || open_hang_s > 0.0 || grab_hang_after >= 0;
    }
    bool any() const { return wraps_device() || no_nudge; }

    using Lookup = std::function<const char *(const char *)>;

    static ZedOneFaults parse(const Lookup &lookup) {
        auto number = [&](const char *name, double fallback) {
            const char *value = lookup(name);
            return (value != nullptr && *value != '\0') ? std::stod(value) : fallback;
        };
        ZedOneFaults faults;
        faults.open_fails = static_cast<int>(number("AB_ZED_ONE_OPEN_FAILS", 0));
        faults.open_hang_s = number("AB_ZED_ONE_OPEN_HANG_S", 0.0);
        faults.grab_hang_after = static_cast<int>(number("AB_ZED_ONE_GRAB_HANG_AFTER", -1));
        faults.grab_hang_s = number("AB_ZED_ONE_GRAB_HANG_S", 3600.0);
        faults.no_nudge = number("AB_ZED_ONE_NO_NUDGE", 0) != 0;
        return faults;
    }

    static ZedOneFaults from_env() {
        return parse([](const char *name) { return std::getenv(name); });
    }
};

class FaultZedOneDevice : public ZedOneDevice {
   public:
    FaultZedOneDevice(std::unique_ptr<ZedOneDevice> inner, ZedOneFaults faults)
        : inner_(std::move(inner)), faults_(faults) {}

    sl::ERROR_CODE open(const sl::InitParametersOne &params) override {
        sleep_s(faults_.open_hang_s);
        if (opens_.fetch_add(1) < faults_.open_fails) {
            return sl::ERROR_CODE::CAMERA_NOT_DETECTED;
        }
        return inner_->open(params);
    }
    void close() override { inner_->close(); }
    sl::ERROR_CODE grab() override {
        if (faults_.grab_hang_after >= 0 && grabs_.fetch_add(1) == faults_.grab_hang_after) {
            sleep_s(faults_.grab_hang_s);
        }
        return inner_->grab();
    }
    uint64_t image_timestamp_ns() override { return inner_->image_timestamp_ns(); }
    std::optional<cv::Mat> retrieve_bgra() override { return inner_->retrieve_bgra(); }
    sl::CameraOneInformation information() override { return inner_->information(); }
    bool is_setting_supported(sl::VIDEO_SETTINGS setting) override {
        return inner_->is_setting_supported(setting);
    }
    sl::ERROR_CODE get_setting(sl::VIDEO_SETTINGS setting, int &value) override {
        return inner_->get_setting(setting, value);
    }
    sl::ERROR_CODE get_range(sl::VIDEO_SETTINGS setting, int &min, int &max) override {
        return inner_->get_range(setting, min, max);
    }
    sl::ERROR_CODE set_setting(sl::VIDEO_SETTINGS setting, int value) override {
        return inner_->set_setting(setting, value);
    }

   private:
    static void sleep_s(double seconds) {
        if (seconds > 0.0) std::this_thread::sleep_for(std::chrono::duration<double>(seconds));
    }

    std::unique_ptr<ZedOneDevice> inner_;
    ZedOneFaults faults_;
    std::atomic<int> opens_{0};
    std::atomic<int> grabs_{0};
};

}  // namespace auto_battlebot
