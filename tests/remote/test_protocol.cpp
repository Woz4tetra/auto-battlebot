#include <gtest/gtest.h>

#include <set>
#include <string>
#include <variant>

#include "remote/protocol.hpp"

namespace auto_battlebot::remote {
namespace {

TEST(RemoteProtocolTest, EveryMessageHasOneUniquePrefixedTopic) {
    std::set<std::string> seen;
    for_each_status_message([&]<typename Message>(std::type_identity<Message>) {
        const auto& options = Message::descriptor()->options();
        const std::string name = status_topic<Message>().name();
        EXPECT_TRUE(options.HasExtension(msg::status_topic)) << Message::descriptor()->full_name();
        EXPECT_FALSE(options.HasExtension(msg::command_topic)) << name;
        EXPECT_TRUE(name.starts_with("/status/")) << name;
        EXPECT_TRUE(seen.insert(name).second) << name;
    });
    for_each_command_message([&]<typename Command>(std::type_identity<Command>) {
        const auto& options = Command::descriptor()->options();
        const std::string name(command_topic<Command>());
        EXPECT_TRUE(options.HasExtension(msg::command_topic)) << Command::descriptor()->full_name();
        EXPECT_FALSE(options.HasExtension(msg::status_topic)) << name;
        EXPECT_TRUE(name.starts_with("/command/")) << name;
        EXPECT_TRUE(seen.insert(name).second) << name;
    });
    EXPECT_EQ(seen.size(), std::tuple_size_v<StatusMessages> + std::variant_size_v<RemoteCommand>);
}

template <typename Message>
int messages_with_topic(const auto& extension) {
    const auto& file = *Message::descriptor()->file();
    int count = 0;
    for (int i = 0; i < file.message_type_count(); ++i) {
        count += file.message_type(i)->options().HasExtension(extension) ? 1 : 0;
    }
    return count;
}

TEST(RemoteProtocolTest, EveryTopicInTheProtoFilesIsInTheTypeLists) {
    EXPECT_EQ(messages_with_topic<msg::status::System>(msg::status_topic),
              static_cast<int>(std::tuple_size_v<StatusMessages>));
    EXPECT_EQ(messages_with_topic<msg::command::ReinitField>(msg::command_topic),
              static_cast<int>(std::variant_size_v<RemoteCommand>));
}

TEST(RemoteProtocolTest, CommandTopicOfNamesTheVariantsMessage) {
    EXPECT_EQ(command_topic_of(RemoteCommand{msg::command::SetAutonomy{}}),
              "/command/set_autonomy");
    EXPECT_EQ(command_topic_of(RemoteCommand{msg::command::ReinitField{}}),
              "/command/reinit_field");
}

}  // namespace
}  // namespace auto_battlebot::remote
