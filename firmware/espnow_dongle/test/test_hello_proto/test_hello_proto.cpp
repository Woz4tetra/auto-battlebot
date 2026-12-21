#include <Arduino.h>
#include <esp_timer.h>
#include <hello.pb.h>
#include <pb_decode.h>
#include <pb_encode.h>
#include <string.h>
#include <unity.h>

namespace {

const uint8_t GOLDEN[] = HELLO_GOLDEN_BYTES;
const int TIMING_FRAMES = 10000;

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

size_t encode(const auto_battlebot_msg_Hello &hello, uint8_t *buffer, size_t size) {
    pb_ostream_t stream = pb_ostream_from_buffer(buffer, size);
    TEST_ASSERT_TRUE(pb_encode(&stream, auto_battlebot_msg_Hello_fields, &hello));
    return stream.bytes_written;
}

void test_encodes_the_golden_bytes() {
    uint8_t buffer[auto_battlebot_msg_Hello_size];
    const size_t written = encode(golden_message(), buffer, sizeof(buffer));
    TEST_ASSERT_EQUAL_UINT32(sizeof(GOLDEN), written);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(GOLDEN, buffer, sizeof(GOLDEN));
}

void test_decodes_the_golden_bytes() {
    auto_battlebot_msg_Hello decoded = auto_battlebot_msg_Hello_init_zero;
    pb_istream_t stream = pb_istream_from_buffer(GOLDEN, sizeof(GOLDEN));
    TEST_ASSERT_TRUE(pb_decode(&stream, auto_battlebot_msg_Hello_fields, &decoded));
    TEST_ASSERT_EQUAL_STRING("hello", decoded.name);
    TEST_ASSERT_TRUE(decoded.stamp_ns == 1732838400123456789LL);
    TEST_ASSERT_EQUAL_UINT32(2, decoded.samples_count);
    TEST_ASSERT_TRUE(decoded.has_maybe);
    TEST_ASSERT_EQUAL_FLOAT(-1.0F, decoded.point.y);
}

void test_reports_encode_and_decode_time() {
    const auto hello = golden_message();
    uint8_t buffer[auto_battlebot_msg_Hello_size];
    int64_t worst_encode = 0;
    const int64_t encode_start = esp_timer_get_time();
    for (int i = 0; i < TIMING_FRAMES; ++i) {
        const int64_t start = esp_timer_get_time();
        encode(hello, buffer, sizeof(buffer));
        worst_encode = max(worst_encode, esp_timer_get_time() - start);
    }
    const int64_t encode_total = esp_timer_get_time() - encode_start;
    int64_t worst_decode = 0;
    const int64_t decode_start = esp_timer_get_time();
    for (int i = 0; i < TIMING_FRAMES; ++i) {
        const int64_t start = esp_timer_get_time();
        auto_battlebot_msg_Hello decoded = auto_battlebot_msg_Hello_init_zero;
        pb_istream_t stream = pb_istream_from_buffer(GOLDEN, sizeof(GOLDEN));
        TEST_ASSERT_TRUE(pb_decode(&stream, auto_battlebot_msg_Hello_fields, &decoded));
        worst_decode = max(worst_decode, esp_timer_get_time() - start);
    }
    const int64_t decode_total = esp_timer_get_time() - decode_start;
    char line[160];
    snprintf(line, sizeof(line),
             "hello %u B, %d frames: encode mean %.2f us worst %lld us, decode mean %.2f us worst "
             "%lld us, cpu %u MHz",
             static_cast<unsigned>(sizeof(GOLDEN)), TIMING_FRAMES,
             encode_total / static_cast<double>(TIMING_FRAMES), worst_encode,
             decode_total / static_cast<double>(TIMING_FRAMES), worst_decode, getCpuFrequencyMhz());
    TEST_MESSAGE(line);
    TEST_ASSERT_LESS_THAN_INT32(100, static_cast<int32_t>(worst_encode));
}

}  // namespace

void setup() {
    delay(2000);
    UNITY_BEGIN();
    RUN_TEST(test_encodes_the_golden_bytes);
    RUN_TEST(test_decodes_the_golden_bytes);
    RUN_TEST(test_reports_encode_and_decode_time);
    UNITY_END();
}

void loop() {}
