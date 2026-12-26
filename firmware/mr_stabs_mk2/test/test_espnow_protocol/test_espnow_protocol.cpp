#include <command_repeater.h>
#include <command_tracker.h>
#include <espnow_protocol.h>
#include <gtest/gtest.h>
#include <string.h>

#include <vector>

using namespace espnow_protocol;

namespace {

struct Received {
    uint8_t type;
    std::vector<uint8_t> payload;
};

void collect(void *context, uint8_t type, const uint8_t *payload, uint8_t length) {
    static_cast<std::vector<Received> *>(context)->push_back(
        {type, std::vector<uint8_t>(payload, payload + length)});
}

std::vector<uint8_t> serial_frame(uint8_t type, const std::vector<uint8_t> &payload) {
    uint8_t buffer[SERIAL_MAX_FRAME];
    const size_t size =
        encode_serial_frame(type, payload.data(), static_cast<uint8_t>(payload.size()), buffer);
    return std::vector<uint8_t>(buffer, buffer + size);
}

DriveCommand command(uint32_t seq, float channel_a = 0.5f) { return {seq, 0, channel_a, 0.0f}; }

}  // namespace

TEST(Crc16, MatchesCcittFalseCheckValue) {
    const char *check = "123456789";
    EXPECT_EQ(crc16_ccitt(reinterpret_cast<const uint8_t *>(check), 9), 0x29B1);
}

TEST(SerialFrame, MagicIsLittleEndianB07B) {
    const auto frame = serial_frame(MSG_COMMAND, {1, 2});
    ASSERT_EQ(frame.size(), 8u);
    EXPECT_EQ(frame[0], 0x7B);
    EXPECT_EQ(frame[1], 0xB0);
    EXPECT_EQ(frame[2], MSG_COMMAND);
    EXPECT_EQ(frame[3], 2);
}

TEST(SerialFrameParser, ParsesFramesSplitAcrossFeeds) {
    std::vector<uint8_t> stream = serial_frame(MSG_COMMAND, {1, 2, 3});
    const auto second = serial_frame(MSG_OTA_END, {});
    stream.insert(stream.end(), second.begin(), second.end());

    SerialFrameParser parser;
    std::vector<Received> got;
    for (uint8_t byte : stream) parser.feed(&byte, 1, collect, &got);

    ASSERT_EQ(got.size(), 2u);
    EXPECT_EQ(got[0].type, MSG_COMMAND);
    EXPECT_EQ(got[0].payload, (std::vector<uint8_t>{1, 2, 3}));
    EXPECT_EQ(got[1].type, MSG_OTA_END);
    EXPECT_TRUE(got[1].payload.empty());
}

TEST(SerialFrameParser, SkipsLeadingTextAndStrayMagicBytes) {
    const std::string text = "\nespnow_dongle mac=d8:3b {\x7b}\n";
    std::vector<uint8_t> stream(text.begin(), text.end());
    const auto frame = serial_frame(MSG_LINK_STATS, {9});
    stream.insert(stream.end(), frame.begin(), frame.end());

    SerialFrameParser parser;
    std::vector<Received> got;
    parser.feed(stream.data(), stream.size(), collect, &got);

    ASSERT_EQ(got.size(), 1u);
    EXPECT_EQ(got[0].type, MSG_LINK_STATS);
}

TEST(SerialFrameParser, BufferNeverExceedsMaxFrame) {
    SerialFrameParser parser;
    std::vector<Received> got;
    std::vector<uint8_t> stream = {0x7B, 0xB0, MSG_COMMAND, 255};
    for (size_t i = 0; i < 3 * SERIAL_MAX_FRAME; i++) stream.push_back(i % 2 ? 0x7B : 0xB0);
    for (const uint8_t byte : stream) {
        parser.feed(&byte, 1, collect, &got);
        ASSERT_LE(parser.buffered(), SERIAL_MAX_FRAME);
    }
}

TEST(SerialFrameParser, CorruptFrameDoesNotHideTheNextOne) {
    auto bad = serial_frame(MSG_COMMAND, {1, 2, 3, 4});
    bad[5] ^= 0xFF;
    const auto good = serial_frame(MSG_TELEMETRY, {7});
    const size_t kCutInsideClaimedLength = 6;
    std::vector<uint8_t> truncated_bad(bad.begin(), bad.begin() + kCutInsideClaimedLength);
    std::vector<uint8_t> stream = truncated_bad;
    stream.insert(stream.end(), good.begin(), good.end());
    stream.insert(stream.end(), good.begin(), good.end());

    SerialFrameParser parser;
    std::vector<Received> got;
    parser.feed(stream.data(), stream.size(), collect, &got);

    ASSERT_GE(got.size(), 1u);
    for (const auto &r : got) EXPECT_EQ(r.type, MSG_TELEMETRY);
    EXPECT_GE(parser.crc_errors(), 1u);
}

TEST(SerialFrameParser, FlushFreesAPartialFrameOfAnyClaimedLength) {
    const auto next = serial_frame(MSG_COMMAND, {1, 2, 3});
    for (int claimed = 0; claimed <= 255; claimed++) {
        const uint8_t length = static_cast<uint8_t>(claimed);
        for (const std::vector<uint8_t> &partial :
             {std::vector<uint8_t>{0x7B}, std::vector<uint8_t>{0x7B, 0xB0, MSG_TELEMETRY, length},
              std::vector<uint8_t>{0x7B, 0xB0, MSG_TELEMETRY, 255, 0x7B, 0xB0, MSG_TELEMETRY,
                                   length}}) {
            SerialFrameParser parser;
            std::vector<Received> got;
            parser.feed(partial.data(), partial.size(), collect, &got);
            parser.feed(SERIAL_PARSER_FLUSH, sizeof(SERIAL_PARSER_FLUSH), collect, &got);
            EXPECT_EQ(parser.buffered(), 0u) << "claimed length " << claimed;
            parser.feed(next.data(), next.size(), collect, &got);
            ASSERT_EQ(got.size(), 1u) << "claimed length " << claimed;
            EXPECT_EQ(got[0].payload, (std::vector<uint8_t>{1, 2, 3}));
        }
    }
}

TEST(AirFrame, RoundTripsAndRejectsForeignMagic) {
    uint8_t out[AIR_MAX_FRAME];
    const uint8_t payload[] = {1, 2, 3};
    const size_t n = encode_air_frame(MSG_COMMAND, payload, sizeof(payload), out);
    EXPECT_EQ(n, AIR_HEADER_SIZE + sizeof(payload));
    EXPECT_TRUE(is_air_frame(out, n));
    out[0] ^= 1;
    EXPECT_FALSE(is_air_frame(out, n));
}

TEST(AirFrame, RefusesPayloadPastTheEspNowLimit) {
    uint8_t payload[AIR_MAX_PAYLOAD + 1] = {};
    uint8_t out[AIR_MAX_FRAME];
    EXPECT_EQ(encode_air_frame(MSG_OTA_CHUNK, payload, sizeof(payload), out), 0u);
    EXPECT_EQ(encode_air_frame(MSG_OTA_CHUNK, payload, AIR_MAX_PAYLOAD, out), AIR_MAX_FRAME);
}

TEST(CommandTracker, NeedsAStreakBeforeFresh) {
    CommandTracker tracker;
    tracker.on_command(command(1), 0);
    EXPECT_FALSE(tracker.fresh(0));
    tracker.on_command(command(2), 4);
    EXPECT_FALSE(tracker.fresh(4));
    tracker.on_command(command(3), 8);
    EXPECT_TRUE(tracker.fresh(8));
}

TEST(CommandTracker, RepeatsOfTheSameSeqKeepItFresh) {
    CommandTracker tracker;
    for (uint32_t t = 0; t <= 200; t += 4) {
        EXPECT_NE(tracker.on_command(command(7), t), CommandTracker::DROPPED_OLD);
    }
    EXPECT_TRUE(tracker.fresh(200));
    EXPECT_EQ(tracker.latest().seq, 7u);
}

TEST(CommandTracker, RepeatDoesNotChangeValues) {
    CommandTracker tracker;
    tracker.on_command(command(4, 0.25f), 0);
    EXPECT_EQ(tracker.on_command(command(4, 0.9f), 4), CommandTracker::ACCEPTED_REPEAT);
    EXPECT_FLOAT_EQ(tracker.latest().channel_a, 0.25f);
}

TEST(CommandTracker, DropsOlderSeq) {
    CommandTracker tracker;
    tracker.on_command(command(10), 0);
    EXPECT_EQ(tracker.on_command(command(9), 4), CommandTracker::DROPPED_OLD);
    EXPECT_EQ(tracker.latest().seq, 10u);
}

TEST(CommandTracker, GoesStaleImmediatelyAndNeedsANewStreak) {
    CommandTracker tracker;
    for (uint32_t seq = 1; seq <= 5; seq++) tracker.on_command(command(seq), seq * 4);
    EXPECT_TRUE(tracker.fresh(20));
    EXPECT_TRUE(tracker.fresh(20 + COMMAND_STALE_MS));
    EXPECT_FALSE(tracker.fresh(20 + COMMAND_STALE_MS + 1));

    const uint32_t back = 20 + COMMAND_STALE_MS + 10;
    tracker.on_command(command(6), back);
    EXPECT_FALSE(tracker.fresh(back));
    tracker.on_command(command(7), back + 4);
    tracker.on_command(command(8), back + 8);
    EXPECT_TRUE(tracker.fresh(back + 8));
}

TEST(CommandTracker, RebaselinesAfterSilenceSoARestartedAppIsHeard) {
    CommandTracker tracker;
    tracker.on_command(command(5000), 0);
    EXPECT_EQ(tracker.on_command(command(1), 100), CommandTracker::DROPPED_OLD);
    EXPECT_EQ(tracker.on_command(command(1), REACQUIRE_SILENCE_MS + 1),
              CommandTracker::ACCEPTED_NEW);
    EXPECT_EQ(tracker.latest().seq, 1u);
}

TEST(CommandTracker, AgeIsMaxBeforeTheFirstCommand) {
    CommandTracker tracker;
    EXPECT_EQ(tracker.age_ms(1000), UINT32_MAX);
    EXPECT_FALSE(tracker.fresh(0));
}

TEST(OtaSequencer, AcceptsOnlyTheNextOffset) {
    OtaSequencer ota;
    ota.begin(500);
    EXPECT_EQ(ota.on_chunk(240, 240), OtaSequencer::DROP);
    EXPECT_EQ(ota.on_chunk(0, 240), OtaSequencer::ACCEPT);
    EXPECT_EQ(ota.on_chunk(0, 240), OtaSequencer::DROP);
    EXPECT_EQ(ota.on_chunk(240, 240), OtaSequencer::ACCEPT);
    EXPECT_EQ(ota.on_chunk(480, 40), OtaSequencer::DROP);
    EXPECT_EQ(ota.on_chunk(480, 20), OtaSequencer::ACCEPT);
    EXPECT_TRUE(ota.complete());
}

TEST(OtaSequencer, AcksEveryEightChunksAndAtTheEnd) {
    OtaSequencer ota;
    ota.begin(10 * 240);
    for (uint32_t i = 0; i < 7; i++) {
        ota.on_chunk(i * 240, 240);
        EXPECT_FALSE(ota.take_ack_due());
    }
    ota.on_chunk(7 * 240, 240);
    EXPECT_TRUE(ota.take_ack_due());
    EXPECT_FALSE(ota.take_ack_due());
    ota.on_chunk(8 * 240, 240);
    EXPECT_FALSE(ota.take_ack_due());
    ota.on_chunk(9 * 240, 240);
    EXPECT_TRUE(ota.take_ack_due());
    EXPECT_TRUE(ota.complete());
}

TEST(OtaSequencer, DropsEverythingWhenIdle) {
    OtaSequencer ota;
    EXPECT_EQ(ota.on_chunk(0, 240), OtaSequencer::DROP);
    ota.begin(240);
    ota.reset();
    EXPECT_EQ(ota.on_chunk(0, 240), OtaSequencer::DROP);
    EXPECT_FALSE(ota.complete());
}

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}

TEST(CommandRepeater, RepeatIsByteIdenticalSoRobotCountsItAsRepeat) {
    CommandRepeater repeater(100, 4000);
    const uint8_t payload[3] = {1, 2, 3};
    repeater.on_command(payload, sizeof(payload), 1000, 1000000);
    const std::vector<uint8_t> first(repeater.frame(), repeater.frame() + repeater.length());

    ASSERT_TRUE(repeater.repeat_due(1004, 1004000));
    const std::vector<uint8_t> repeat(repeater.frame(), repeater.frame() + repeater.length());
    EXPECT_EQ(first, repeat);
}

TEST(CommandRepeater, WaitsOnePeriodBetweenRepeats) {
    CommandRepeater repeater(100, 4000);
    const uint8_t payload[1] = {7};
    repeater.on_command(payload, sizeof(payload), 1000, 1000000);

    EXPECT_FALSE(repeater.repeat_due(1002, 1002000));
    EXPECT_TRUE(repeater.repeat_due(1004, 1004000));
    EXPECT_FALSE(repeater.repeat_due(1006, 1006000));
}

TEST(CommandRepeater, StopsRepeatingOnceHostIsSilent) {
    CommandRepeater repeater(100, 4000);
    const uint8_t payload[1] = {7};
    repeater.on_command(payload, sizeof(payload), 1000, 1000000);

    EXPECT_TRUE(repeater.repeat_due(1099, 1099000));
    EXPECT_FALSE(repeater.repeat_due(1100, 1100000));
    EXPECT_FALSE(repeater.commanding(1100));
}

TEST(CommandRepeater, NeverRepeatsBeforeFirstCommand) {
    CommandRepeater repeater(100, 4000);
    EXPECT_FALSE(repeater.repeat_due(10, 10000));
}

TEST(OtaShouldAbort, ArmingAbortsAnActiveTransfer) {
    EXPECT_TRUE(ota_should_abort(true, true, 100, 90, 5000));
    EXPECT_FALSE(ota_should_abort(false, true, 100, 90, 5000));
}

TEST(OtaShouldAbort, SilenceAbortsOnlyPastTheLimit) {
    EXPECT_FALSE(ota_should_abort(true, false, 5090, 90, 5000));
    EXPECT_TRUE(ota_should_abort(true, false, 5091, 90, 5000));
}
