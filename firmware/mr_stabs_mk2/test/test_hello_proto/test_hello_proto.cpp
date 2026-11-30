#include <gtest/gtest.h>
#include <hello.pb.h>
#include <pb_decode.h>
#include <pb_encode.h>

#include <cstring>
#include <fstream>
#include <string>
#include <vector>

namespace {

std::vector<uint8_t> read_golden() {
    std::ifstream file(std::string(HELLO_GOLDEN_PATH));
    std::string hex;
    file >> hex;
    std::vector<uint8_t> bytes;
    for (size_t i = 0; i + 1 < hex.size(); i += 2) {
        bytes.push_back(static_cast<uint8_t>(std::stoi(hex.substr(i, 2), nullptr, 16)));
    }
    return bytes;
}

auto_battlebot_msg_Hello golden_message() {
    auto_battlebot_msg_Hello hello = auto_battlebot_msg_Hello_init_zero;
    strcpy(hello.name, "hello");
    hello.value = 1.5;
    hello.stamp_ns = 1732838400123456789LL;
    hello.samples_count = 2;
    hello.samples[0] = 0.25F;
    hello.samples[1] = -2.0F;
    hello.kind = auto_battlebot_msg_Hello_Kind_KIND_GREETING;
    hello.has_maybe = true;
    hello.maybe = 0.0F;
    hello.has_point = true;
    hello.point.x = 1.0F;
    hello.point.y = -1.0F;
    return hello;
}

TEST(HelloProto, EncodesTheGoldenBytes) {
    const auto hello = golden_message();
    uint8_t buffer[auto_battlebot_msg_Hello_size];
    pb_ostream_t stream = pb_ostream_from_buffer(buffer, sizeof(buffer));
    ASSERT_TRUE(pb_encode(&stream, auto_battlebot_msg_Hello_fields, &hello));
    EXPECT_EQ(std::vector<uint8_t>(buffer, buffer + stream.bytes_written), read_golden());
}

TEST(HelloProto, DecodesTheGoldenBytes) {
    const auto golden = read_golden();
    auto_battlebot_msg_Hello decoded = auto_battlebot_msg_Hello_init_zero;
    pb_istream_t stream = pb_istream_from_buffer(golden.data(), golden.size());
    ASSERT_TRUE(pb_decode(&stream, auto_battlebot_msg_Hello_fields, &decoded));
    EXPECT_STREQ(decoded.name, "hello");
    EXPECT_EQ(decoded.stamp_ns, 1732838400123456789LL);
    EXPECT_EQ(decoded.samples_count, 2U);
    EXPECT_TRUE(decoded.has_maybe);
    EXPECT_FLOAT_EQ(decoded.point.y, -1.0F);
}

}  // namespace

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
