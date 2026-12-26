#include <gtest/gtest.h>

#include "msg/camera_conversions.hpp"
#include "msg/enum_conversions.hpp"

namespace auto_battlebot {
namespace {

template <typename Enum>
void expect_names_match_and_round_trip() {
    using Msg = decltype(to_msg(Enum{}));
    for (const Enum value : magic_enum::enum_values<Enum>()) {
        const std::string wire(google::protobuf::GetEnumDescriptor<Msg>()
                                   ->FindValueByNumber(static_cast<int>(to_msg(value)))
                                   ->name());
        EXPECT_TRUE(wire.ends_with("_" + std::string(magic_enum::enum_name(value)))) << wire;
        EXPECT_EQ(from_msg<Enum>(to_msg(value)), value) << wire;
    }
    EXPECT_FALSE(from_msg<Enum>(static_cast<Msg>(0)).has_value());
    EXPECT_FALSE(from_msg<Enum>(static_cast<Msg>(99)).has_value());
}

TEST(MsgConversionsTest, EnumsMatchTheirMessageValues) {
    expect_names_match_and_round_trip<BehaviorMode>();
    expect_names_match_and_round_trip<SystemAction>();
    expect_names_match_and_round_trip<CameraProfileAction>();
    expect_names_match_and_round_trip<AntiBanding>();
}

TEST(MsgConversionsTest, CameraSettingsRoundTrip) {
    const CameraSettings settings{.auto_exposure = false,
                                  .exposure_us = 2500,
                                  .analog_gain_mdb = 3000,
                                  .digital_gain = 2,
                                  .auto_white_balance = false,
                                  .white_balance_k = 5200,
                                  .saturation = 6,
                                  .gamma = 7,
                                  .sharpness = 8,
                                  .anti_banding = AntiBanding::HZ_60};
    EXPECT_EQ(from_msg(to_msg(settings)), settings);
    EXPECT_EQ(from_msg(to_msg(CameraSettings{})), CameraSettings{});
    EXPECT_FALSE(from_msg(msg::CameraSettings{}).has_value());
}

TEST(MsgConversionsTest, CameraLimitsKeepEveryRange) {
    CameraSettingLimits limits;
    limits.exposure_us = {.supported = true, .min = 28, .max = 16666};
    limits.sharpness = {.supported = true, .min = 0, .max = 8};
    const msg::CameraSettingLimits out = to_msg(limits);
    EXPECT_TRUE(out.exposure_us().supported());
    EXPECT_EQ(out.exposure_us().min(), 28);
    EXPECT_EQ(out.exposure_us().max(), 16666);
    EXPECT_EQ(out.sharpness().max(), 8);
    EXPECT_FALSE(out.gamma().supported());
}

}  // namespace
}  // namespace auto_battlebot
