#include <espnow_protocol.h>
#include <gtest/gtest.h>
#include <link.pb.h>
#include <pb_decode.h>
#include <pb_encode.h>

#include <fstream>
#include <string>
#include <vector>

using espnow_protocol::AIR_MAX_PAYLOAD;

static_assert(auto_battlebot_msg_link_Command_size == 20, "Command worst case");
static_assert(auto_battlebot_msg_link_Telemetry_size == 237, "Telemetry worst case");
static_assert(auto_battlebot_msg_link_TunableSet_size == 7, "TunableSet worst case");
static_assert(auto_battlebot_msg_link_LinkStats_size == 32, "LinkStats worst case");
static_assert(auto_battlebot_msg_link_Telemetry_size <= AIR_MAX_PAYLOAD,
              "telemetry must fit one air frame");

namespace {

std::vector<uint8_t> read_golden(const std::string &name) {
    std::ifstream file(std::string(MSG_FIXTURE_DIR) + "/" + name + ".hex");
    std::string hex;
    file >> hex;
    std::vector<uint8_t> bytes;
    for (size_t i = 0; i + 1 < hex.size(); i += 2) {
        bytes.push_back(static_cast<uint8_t>(std::stoi(hex.substr(i, 2), nullptr, 16)));
    }
    return bytes;
}

template <typename Message>
Message decode(const pb_msgdesc_t *fields, const std::vector<uint8_t> &bytes) {
    Message message = {};
    pb_istream_t stream = pb_istream_from_buffer(bytes.data(), bytes.size());
    EXPECT_TRUE(pb_decode(&stream, fields, &message)) << PB_GET_ERROR(&stream);
    return message;
}

template <typename Message>
std::vector<uint8_t> encode(const pb_msgdesc_t *fields, const Message &message) {
    uint8_t buffer[AIR_MAX_PAYLOAD];
    pb_ostream_t stream = pb_ostream_from_buffer(buffer, sizeof(buffer));
    EXPECT_TRUE(pb_encode(&stream, fields, &message)) << PB_GET_ERROR(&stream);
    return {buffer, buffer + stream.bytes_written};
}

template <typename Message>
void expect_round_trip(const pb_msgdesc_t *fields, const std::string &name) {
    const auto golden = read_golden(name);
    ASSERT_FALSE(golden.empty()) << name;
    EXPECT_EQ(encode(fields, decode<Message>(fields, golden)), golden) << name;
}

TEST(LinkProto, EveryMessageRoundTripsTheGoldenBytes) {
    expect_round_trip<auto_battlebot_msg_link_Command>(auto_battlebot_msg_link_Command_fields,
                                                       "link_command");
    expect_round_trip<auto_battlebot_msg_link_Telemetry>(auto_battlebot_msg_link_Telemetry_fields,
                                                         "link_telemetry");
    expect_round_trip<auto_battlebot_msg_link_TunableSet>(auto_battlebot_msg_link_TunableSet_fields,
                                                          "link_tunable_set");
    expect_round_trip<auto_battlebot_msg_link_LinkStats>(auto_battlebot_msg_link_LinkStats_fields,
                                                         "link_stats");
}

TEST(LinkProto, TheGoldenTelemetryIsTheWorstCase) {
    EXPECT_EQ(read_golden("link_telemetry").size(),
              static_cast<size_t>(auto_battlebot_msg_link_Telemetry_size));
}

TEST(LinkProto, CommandFieldsHoldTheGoldenValues) {
    const auto command = decode<auto_battlebot_msg_link_Command>(
        auto_battlebot_msg_link_Command_fields, read_golden("link_command"));
    EXPECT_EQ(command.seq, 0x01020304u);
    EXPECT_EQ(command.jetson_tx_us, 4000000000u);
    EXPECT_FLOAT_EQ(command.channel_a, -0.25F);
    EXPECT_FLOAT_EQ(command.channel_b, 1.0F);
}

TEST(LinkProto, AbsentOptionalsAreNotZeros) {
    const auto_battlebot_msg_link_Telemetry empty = {};
    const auto decoded = decode<auto_battlebot_msg_link_Telemetry>(
        auto_battlebot_msg_link_Telemetry_fields,
        encode(auto_battlebot_msg_link_Telemetry_fields, empty));
    EXPECT_FALSE(decoded.has_vbat);
    EXPECT_FALSE(decoded.has_ibat);
    EXPECT_FALSE(decoded.has_yaw_rate_cmd);
    const auto full = decode<auto_battlebot_msg_link_Telemetry>(
        auto_battlebot_msg_link_Telemetry_fields, read_golden("link_telemetry"));
    EXPECT_TRUE(full.has_vbat);
    EXPECT_TRUE(full.espnow.has_espnow_age_ms);
}

}  // namespace

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
