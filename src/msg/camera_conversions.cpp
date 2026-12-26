#include "msg/camera_conversions.hpp"

#include "msg/enum_conversions.hpp"

namespace auto_battlebot {
namespace {

void set_range(const CameraSettingRange& range, msg::CameraSettingRange* out) {
    out->set_supported(range.supported);
    out->set_min(range.min);
    out->set_max(range.max);
}

}  // namespace

msg::CameraSettings to_msg(const CameraSettings& settings) {
    msg::CameraSettings out;
    out.set_auto_exposure(settings.auto_exposure);
    out.set_exposure_us(settings.exposure_us);
    out.set_analog_gain_mdb(settings.analog_gain_mdb);
    out.set_digital_gain(settings.digital_gain);
    out.set_auto_white_balance(settings.auto_white_balance);
    out.set_white_balance_k(settings.white_balance_k);
    out.set_saturation(settings.saturation);
    out.set_gamma(settings.gamma);
    out.set_sharpness(settings.sharpness);
    out.set_anti_banding(to_msg(settings.anti_banding));
    return out;
}

msg::CameraSettingLimits to_msg(const CameraSettingLimits& limits) {
    msg::CameraSettingLimits out;
    set_range(limits.exposure_us, out.mutable_exposure_us());
    set_range(limits.analog_gain_mdb, out.mutable_analog_gain_mdb());
    set_range(limits.digital_gain, out.mutable_digital_gain());
    set_range(limits.white_balance_k, out.mutable_white_balance_k());
    set_range(limits.saturation, out.mutable_saturation());
    set_range(limits.gamma, out.mutable_gamma());
    set_range(limits.sharpness, out.mutable_sharpness());
    set_range(limits.anti_banding, out.mutable_anti_banding());
    return out;
}

std::optional<CameraSettings> from_msg(const msg::CameraSettings& message) {
    const auto anti_banding = from_msg<AntiBanding>(message.anti_banding());
    if (!anti_banding) return std::nullopt;
    CameraSettings out;
    out.auto_exposure = message.auto_exposure();
    out.exposure_us = message.exposure_us();
    out.analog_gain_mdb = message.analog_gain_mdb();
    out.digital_gain = message.digital_gain();
    out.auto_white_balance = message.auto_white_balance();
    out.white_balance_k = message.white_balance_k();
    out.saturation = message.saturation();
    out.gamma = message.gamma();
    out.sharpness = message.sharpness();
    out.anti_banding = *anti_banding;
    return out;
}

}  // namespace auto_battlebot
