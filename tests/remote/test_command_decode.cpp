#include <gtest/gtest.h>

#include <string>

#include "command_builders.hpp"
#include "remote/command_decode.hpp"

namespace auto_battlebot::remote {
namespace {

std::optional<RemoteCommand> decode(std::string_view topic, std::string_view encoding,
                                    const std::string& payload) {
    return decode_command(topic, encoding, reinterpret_cast<const std::byte*>(payload.data()),
                          payload.size());
}

std::optional<RemoteCommand> decode_json(std::string_view topic, const std::string& text) {
    return decode(topic, "json", text);
}

template <typename Command>
std::optional<RemoteCommand> decode_proto(const Command& command) {
    return decode(command_topic<Command>(), "protobuf", command.SerializeAsString());
}

TEST(CommandDecodeTest, FoxglovePublishPanelReinitsTheField) {
    for (const char* text : {"{}", "", R"({"data": 1})"}) {
        const auto command = decode_json("/command/reinit_field", text);
        ASSERT_TRUE(command.has_value()) << text;
        EXPECT_TRUE(std::holds_alternative<msg::command::ReinitField>(*command)) << text;
    }
}

TEST(CommandDecodeTest, ProtobufPayloadDecodes) {
    auto command = decode_proto(commands::opponent_count(2));
    ASSERT_TRUE(command.has_value());
    EXPECT_EQ(std::get<msg::command::SetOpponentCount>(*command).count(), 2);

    command = decode_proto(commands::system_action(SystemAction::POWEROFF_HOST));
    ASSERT_TRUE(command.has_value());
    EXPECT_EQ(std::get<msg::command::SystemAction>(*command).action(),
              msg::SYSTEM_ACTION_POWEROFF_HOST);

    EXPECT_TRUE(decode_proto(msg::command::ReinitField{}).has_value());
    EXPECT_TRUE(decode_proto(commands::autonomy(false)).has_value());
    EXPECT_TRUE(decode_proto(commands::camera_settings(CameraSettings{})).has_value());
}

TEST(CommandDecodeTest, ProtobufWithAnUnsetEnumOrMessageIsRefused) {
    EXPECT_FALSE(decode_proto(msg::command::SetBehaviorMode{}).has_value());
    EXPECT_FALSE(decode_proto(msg::command::SystemAction{}).has_value());
    EXPECT_FALSE(decode_proto(msg::command::CameraProfile{}).has_value());
    EXPECT_FALSE(decode_proto(msg::command::SetCameraSettings{}).has_value());

    msg::command::SetCameraSettings no_banding;
    no_banding.mutable_settings()->set_exposure_us(5000);
    EXPECT_FALSE(decode_proto(no_banding).has_value());

    msg::command::SystemAction unknown;
    unknown.set_action(static_cast<msg::SystemAction>(99));
    EXPECT_FALSE(decode_proto(unknown).has_value());
}

TEST(CommandDecodeTest, JsonPayloadDecodes) {
    auto command = decode_json("/command/set_opponent_count", R"({"count": 2})");
    ASSERT_TRUE(command.has_value());
    EXPECT_EQ(std::get<msg::command::SetOpponentCount>(*command).count(), 2);

    command = decode_json("/command/system_action", R"({"action": "SYSTEM_ACTION_REBOOT_HOST"})");
    ASSERT_TRUE(command.has_value());
    EXPECT_EQ(std::get<msg::command::SystemAction>(*command).action(),
              msg::SYSTEM_ACTION_REBOOT_HOST);
}

TEST(CommandDecodeTest, JsonMissingAFieldIsRefused) {
    EXPECT_FALSE(decode_json("/command/set_opponent_count", "{}").has_value());
    EXPECT_FALSE(decode_json("/command/set_recording", "{}").has_value());
    EXPECT_FALSE(decode_json("/command/set_autonomy", R"({"enable": true})").has_value());
    EXPECT_FALSE(
        decode_json("/command/set_camera_settings", R"({"settings": {"gamma": 3}})").has_value());
}

TEST(CommandDecodeTest, BadInputReturnsNulloptWithoutThrowing) {
    EXPECT_FALSE(decode_json("/command/set_opponent_count", R"({"count": 2.5})").has_value());
    EXPECT_FALSE(decode_json("/command/set_autonomy", R"({"enabled": 1})").has_value());
    EXPECT_FALSE(decode_json("/command/system_action", R"({"action": "explode"})").has_value());
    EXPECT_FALSE(decode_json("/command/set_autonomy", "{not json").has_value());
    EXPECT_FALSE(decode_json("/command/set_autonomy", "[]").has_value());
    EXPECT_FALSE(decode_json("/command/not_a_command", "{}").has_value());
    EXPECT_FALSE(decode_json("/reinit_field", "{}").has_value());
    EXPECT_FALSE(decode("/command/set_autonomy", "protobuf", "{\"enabled\": true}").has_value());
    EXPECT_FALSE(decode("/command/reinit_field", "cdr", "").has_value());
}

}  // namespace
}  // namespace auto_battlebot::remote
