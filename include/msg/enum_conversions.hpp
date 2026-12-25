#pragma once

#include <magic_enum.hpp>
#include <optional>

#include "auto_battlebot/msg/camera.pb.h"
#include "auto_battlebot/msg/common.pb.h"
#include "enums/anti_banding.hpp"
#include "enums/behavior_mode.hpp"
#include "enums/camera_profile_action.hpp"
#include "enums/system_action.hpp"

namespace auto_battlebot {

namespace detail {

template <typename Enum>
struct MsgEnum;
template <>
struct MsgEnum<BehaviorMode> {
    using type = msg::BehaviorMode;
};
template <>
struct MsgEnum<SystemAction> {
    using type = msg::SystemAction;
};
template <>
struct MsgEnum<CameraProfileAction> {
    using type = msg::CameraProfileAction;
};
template <>
struct MsgEnum<AntiBanding> {
    using type = msg::AntiBanding;
};

}  // namespace detail

template <typename Enum>
constexpr typename detail::MsgEnum<Enum>::type to_msg(Enum value) {
    return static_cast<typename detail::MsgEnum<Enum>::type>(static_cast<int>(value) + 1);
}

template <typename Enum>
std::optional<Enum> from_msg(typename detail::MsgEnum<Enum>::type value) {
    return magic_enum::enum_cast<Enum>(static_cast<int>(value) - 1);
}

static_assert(to_msg(BehaviorMode::ATTACK) == msg::BEHAVIOR_MODE_ATTACK);
static_assert(to_msg(BehaviorMode::RUN_AWAY) == msg::BEHAVIOR_MODE_RUN_AWAY);
static_assert(magic_enum::enum_count<BehaviorMode>() + 1 == msg::BehaviorMode_ARRAYSIZE);

static_assert(to_msg(SystemAction::REBOOT_HOST) == msg::SYSTEM_ACTION_REBOOT_HOST);
static_assert(to_msg(SystemAction::POWEROFF_HOST) == msg::SYSTEM_ACTION_POWEROFF_HOST);
static_assert(magic_enum::enum_count<SystemAction>() + 1 == msg::SystemAction_ARRAYSIZE);

static_assert(to_msg(CameraProfileAction::APPLY) == msg::CAMERA_PROFILE_ACTION_APPLY);
static_assert(to_msg(CameraProfileAction::SAVE) == msg::CAMERA_PROFILE_ACTION_SAVE);
static_assert(to_msg(CameraProfileAction::DELETE) == msg::CAMERA_PROFILE_ACTION_DELETE);
static_assert(magic_enum::enum_count<CameraProfileAction>() + 1 ==
              msg::CameraProfileAction_ARRAYSIZE);

static_assert(to_msg(AntiBanding::OFF) == msg::ANTI_BANDING_OFF);
static_assert(to_msg(AntiBanding::AUTO) == msg::ANTI_BANDING_AUTO);
static_assert(to_msg(AntiBanding::HZ_50) == msg::ANTI_BANDING_HZ_50);
static_assert(to_msg(AntiBanding::HZ_60) == msg::ANTI_BANDING_HZ_60);
static_assert(magic_enum::enum_count<AntiBanding>() + 1 == msg::AntiBanding_ARRAYSIZE);

}  // namespace auto_battlebot
