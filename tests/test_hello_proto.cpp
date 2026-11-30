#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <string>

#include "auto_battlebot/msg/hello.pb.h"

namespace auto_battlebot {
namespace {
std::string read_golden() {
    const auto path =
        std::filesystem::path(__FILE__).parent_path() / "fixtures" / "msg" / "hello.hex";
    std::ifstream file(path);
    std::string hex;
    file >> hex;
    std::string bytes;
    for (size_t i = 0; i + 1 < hex.size(); i += 2) {
        bytes.push_back(static_cast<char>(std::stoi(hex.substr(i, 2), nullptr, 16)));
    }
    return bytes;
}

msg::Hello golden_message() {
    msg::Hello hello;
    hello.set_name("hello");
    hello.set_value(1.5);
    hello.set_stamp_ns(1732838400123456789);
    hello.add_samples(0.25F);
    hello.add_samples(-2.0F);
    hello.set_kind(msg::Hello::KIND_GREETING);
    hello.set_maybe(0.0F);
    hello.mutable_point()->set_x(1.0F);
    hello.mutable_point()->set_y(-1.0F);
    return hello;
}
}  // namespace

TEST(HelloProtoTest, EncodesTheGoldenBytes) {
    EXPECT_EQ(golden_message().SerializeAsString(), read_golden());
}

TEST(HelloProtoTest, DecodesTheGoldenBytes) {
    msg::Hello decoded;
    ASSERT_TRUE(decoded.ParseFromString(read_golden()));
    EXPECT_EQ(decoded.name(), "hello");
    EXPECT_EQ(decoded.stamp_ns(), 1732838400123456789);
    ASSERT_EQ(decoded.samples_size(), 2);
    EXPECT_FLOAT_EQ(decoded.samples(1), -2.0F);
    EXPECT_EQ(decoded.kind(), msg::Hello::KIND_GREETING);
    EXPECT_TRUE(decoded.has_maybe());
    EXPECT_FLOAT_EQ(decoded.point().y(), -1.0F);
    EXPECT_EQ(decoded.GetDescriptor()->full_name(), "auto_battlebot.msg.Hello");
}
}  // namespace auto_battlebot
