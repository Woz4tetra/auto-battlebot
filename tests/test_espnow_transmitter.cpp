#include <espnow_protocol.h>
#include <fcntl.h>
#include <gtest/gtest.h>
#include <pty.h>
#include <sys/inotify.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "diagnostics_logger/diagnostics_logger.hpp"
#include "transmitter/config.hpp"
#include "transmitter/espnow_transmitter.hpp"

namespace auto_battlebot {

class EspNowTransmitterPtyTest : public ::testing::Test {
   protected:
    void SetUp() override {
        char name[256];
        ASSERT_EQ(openpty(&master_, &slave_, name, nullptr, nullptr), 0);
        path_ = name;
        fcntl(master_, F_SETFL, fcntl(master_, F_GETFL) | O_NONBLOCK);
    }
    void TearDown() override {
        close(master_);
        close(slave_);
    }

    std::vector<uint8_t> read_master() {
        std::vector<uint8_t> bytes;
        uint8_t buffer[512];
        for (int i = 0; i < 50; i++) {
            const ssize_t n = read(master_, buffer, sizeof(buffer));
            if (n > 0) {
                bytes.insert(bytes.end(), buffer, buffer + n);
            } else if (!bytes.empty()) {
                break;
            } else {
                usleep(1000);
            }
        }
        return bytes;
    }

    int master_ = -1;
    int slave_ = -1;
    std::string path_;
};

bool update_until_connected(EspNowTransmitter &transmitter) {
    const auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start < std::chrono::seconds(5)) {
        transmitter.update();
        if (transmitter.get_status().connected) return true;
        usleep(1000);
    }
    return false;
}

struct ParsedFrame {
    uint8_t type;
    std::vector<uint8_t> payload;
};

void collect_frame(void *context, uint8_t type, const uint8_t *payload, uint8_t length) {
    static_cast<std::vector<ParsedFrame> *>(context)->push_back(
        {type, std::vector<uint8_t>(payload, payload + length)});
}

TEST_F(EspNowTransmitterPtyTest, SendsProcessedCommandsWithIncreasingSeqOnlyWhileEnabled) {
    EspNowTransmitterConfiguration config;
    config.dongle_serial_path = path_;
    config.reverse_angular_channel = true;
    EspNowTransmitter transmitter(config, nullptr, nullptr);
    ASSERT_TRUE(transmitter.initialize());

    read_master();
    transmitter.send({0.5, 0.0, 0.25});
    EXPECT_TRUE(read_master().empty());

    transmitter.enable();
    transmitter.send({0.5, 0.0, 0.25});
    transmitter.send({0.25, 0.0, 0.0});
    const std::vector<uint8_t> bytes = read_master();

    espnow_protocol::SerialFrameParser parser;
    std::vector<ParsedFrame> frames;
    parser.feed(bytes.data(), bytes.size(), collect_frame, &frames);
    ASSERT_EQ(frames.size(), 2u);
    ASSERT_EQ(frames[0].type, espnow_protocol::MSG_COMMAND);
    msg::link::Command first, second;
    ASSERT_TRUE(
        first.ParseFromArray(frames[0].payload.data(), static_cast<int>(frames[0].payload.size())));
    ASSERT_TRUE(second.ParseFromArray(frames[1].payload.data(),
                                      static_cast<int>(frames[1].payload.size())));
    EXPECT_EQ(second.seq(), first.seq() + 1);
    EXPECT_FLOAT_EQ(first.channel_a(), 0.5f);
    EXPECT_FLOAT_EQ(first.channel_b(), -0.25f) << "reversed, same as the OpenTX child";
    EXPECT_FLOAT_EQ(second.channel_a(), 0.25f);
}

TEST_F(EspNowTransmitterPtyTest, FirstCommandGetsPastADonglePartialFrame) {
    const uint8_t echoed_header[] = {0x7B, 0xB0, espnow_protocol::MSG_TELEMETRY, 255};
    espnow_protocol::SerialFrameParser dongle_parser;
    std::vector<ParsedFrame> frames;
    dongle_parser.feed(echoed_header, sizeof(echoed_header), collect_frame, &frames);

    EspNowTransmitterConfiguration config;
    config.dongle_serial_path = path_;
    EspNowTransmitter transmitter(config, nullptr, nullptr);
    ASSERT_TRUE(transmitter.initialize());
    transmitter.enable();
    transmitter.send({0.5, 0.0, 0.0});

    const std::vector<uint8_t> bytes = read_master();
    dongle_parser.feed(bytes.data(), bytes.size(), collect_frame, &frames);
    ASSERT_EQ(frames.size(), 1u);
    EXPECT_EQ(frames[0].type, espnow_protocol::MSG_COMMAND);
}

TEST_F(EspNowTransmitterPtyTest, ReopensUntilTheFlushIsWritten) {
    const uint8_t echoed_header[] = {0x7B, 0xB0, espnow_protocol::MSG_TELEMETRY, 255};
    espnow_protocol::SerialFrameParser dongle_parser;
    std::vector<ParsedFrame> frames;
    dongle_parser.feed(echoed_header, sizeof(echoed_header), collect_frame, &frames);

    EspNowTransmitterConfiguration config;
    config.dongle_serial_path = path_;
    EspNowTransmitter transmitter(config, nullptr, nullptr);
    transmitter.enable();
    ASSERT_EQ(tcflow(slave_, TCOOFF), 0);
    EXPECT_FALSE(transmitter.initialize());
    ASSERT_EQ(tcflow(slave_, TCOON), 0);
    ASSERT_TRUE(update_until_connected(transmitter));
    transmitter.send({0.5, 0.0, 0.0});

    const std::vector<uint8_t> bytes = read_master();
    dongle_parser.feed(bytes.data(), bytes.size(), collect_frame, &frames);
    ASSERT_EQ(frames.size(), 1u);
    EXPECT_EQ(frames[0].type, espnow_protocol::MSG_COMMAND);
}

TEST_F(EspNowTransmitterPtyTest, SlowReopenDoesNotBlockTheControlThread) {
    constexpr auto kSlowOpen = std::chrono::milliseconds(500);
    std::atomic<int> opens{0};
    std::atomic<bool> reopened_on_caller{false};
    const auto caller = std::this_thread::get_id();
    EspNowTransmitterConfiguration config;
    config.dongle_serial_path = path_;
    config.reconnect_interval_s = 0.1;
    EspNowTransmitter transmitter(config, nullptr, nullptr, [&](const std::string &path) {
        if (opens++ > 0) {
            if (std::this_thread::get_id() == caller) reopened_on_caller = true;
            std::this_thread::sleep_for(kSlowOpen);
        }
        return EspNowTransmitter::open_dongle(path);
    });
    ASSERT_TRUE(transmitter.initialize());
    transmitter.enable();

    bool was_disconnected = false;
    std::chrono::steady_clock::duration longest{};
    const auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start < std::chrono::seconds(5)) {
        const auto before = std::chrono::steady_clock::now();
        transmitter.update();
        transmitter.send({0.5, 0.0, 0.0});
        longest = std::max(longest, std::chrono::steady_clock::now() - before);
        const bool connected = transmitter.get_status().connected;
        if (!connected) was_disconnected = true;
        if (was_disconnected && connected) break;
        read_master();
    }
    EXPECT_TRUE(was_disconnected);
    EXPECT_TRUE(transmitter.get_status().connected);
    EXPECT_FALSE(reopened_on_caller);
    EXPECT_LT(longest, kSlowOpen / 5);
}

TEST_F(EspNowTransmitterPtyTest, ReconnectsToANewPortAfterTheOldOneHangsUp) {
    std::string current_path = path_;
    EspNowTransmitterConfiguration config;
    EspNowTransmitter transmitter(config, nullptr, nullptr, [&](const std::string &) {
        return EspNowTransmitter::open_dongle(current_path);
    });
    ASSERT_TRUE(transmitter.initialize());
    transmitter.enable();
    transmitter.send({0.5, 0.0, 0.0});
    const uint64_t sent_before = transmitter.link_report().commands_sent;

    close(master_);
    close(slave_);
    SetUp();
    current_path = path_;
    transmitter.send({0.5, 0.0, 0.0});
    EXPECT_FALSE(transmitter.get_status().connected);
    ASSERT_TRUE(update_until_connected(transmitter));
    transmitter.send({0.5, 0.0, 0.0});
    EXPECT_EQ(transmitter.link_report().commands_sent, sent_before + 1);
}

bool logged_silent_reconnect() {
    for (const auto &snapshot :
         DiagnosticsLogger::get_logger("espnow_transmitter")->get_snapshots()) {
        if (snapshot.subsection == "dongle_silent_reconnecting" &&
            !snapshot.is_repeat_of_earlier_message)
            return true;
    }
    return false;
}

TEST(EspNowTransmitterReopenTest, ReopenAttemptsAreRateLimited) {
    const std::filesystem::path path =
        std::filesystem::temp_directory_path() / "auto_battlebot_dongle_probe";
    std::ofstream(path).put('x');
    const int watch_fd = inotify_init1(IN_NONBLOCK);
    ASSERT_GE(watch_fd, 0);
    ASSERT_GE(inotify_add_watch(watch_fd, path.c_str(), IN_OPEN), 0);

    EspNowTransmitterConfiguration config;
    config.dongle_serial_path = path.string();
    config.reconnect_interval_s = 0.25;
    EspNowTransmitter transmitter(config, nullptr, nullptr);
    int opens = 0;
    const auto drain_opens = [&] {
        alignas(inotify_event) char buffer[4096];
        ssize_t n;
        while ((n = read(watch_fd, buffer, sizeof(buffer))) > 0) {
            for (ssize_t offset = 0; offset < n;) {
                const auto *event = reinterpret_cast<const inotify_event *>(buffer + offset);
                if (event->mask & IN_OPEN) ++opens;
                offset += static_cast<ssize_t>(sizeof(inotify_event) + event->len);
            }
        }
    };
    const auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start < std::chrono::milliseconds(450)) {
        transmitter.update();
        drain_opens();
        usleep(10000);
    }

    close(watch_fd);
    std::filesystem::remove(path);
    EXPECT_GE(opens, 1);
    EXPECT_LE(opens, 2);
}

TEST_F(EspNowTransmitterPtyTest, SilentDongleIsNotClosedBeforeTheReopenIntervalElapses) {
    EspNowTransmitterConfiguration config;
    config.dongle_serial_path = path_;
    config.reconnect_interval_s = 0.7;
    EspNowTransmitter transmitter(config, nullptr, nullptr);
    auto logger = DiagnosticsLogger::get_logger("espnow_transmitter");
    ASSERT_TRUE(transmitter.initialize());
    logger->clear();

    const auto run_for = [&](std::chrono::milliseconds duration) {
        const auto start = std::chrono::steady_clock::now();
        while (std::chrono::steady_clock::now() - start < duration) {
            transmitter.update();
            usleep(10000);
        }
    };
    run_for(std::chrono::milliseconds(600));
    EXPECT_FALSE(logged_silent_reconnect());
    run_for(std::chrono::milliseconds(300));
    EXPECT_TRUE(logged_silent_reconnect());
}

TEST_F(EspNowTransmitterPtyTest, ReopensTheDongleOnlyAfterItGoesSilent) {
    EspNowTransmitterConfiguration config;
    config.dongle_serial_path = path_;
    config.reconnect_interval_s = 0.25;
    EspNowTransmitter transmitter(config, nullptr, nullptr);
    auto logger = DiagnosticsLogger::get_logger("espnow_transmitter");
    ASSERT_TRUE(transmitter.initialize());
    logger->clear();

    msg::link::LinkStats stats;
    stats.set_channel(1);
    const std::string payload = stats.SerializeAsString();
    uint8_t frame[espnow_protocol::SERIAL_MAX_FRAME];
    const size_t n = espnow_protocol::encode_serial_frame(
        espnow_protocol::MSG_LINK_STATS, reinterpret_cast<const uint8_t *>(payload.data()),
        static_cast<uint8_t>(payload.size()), frame);
    const auto start = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - start < std::chrono::milliseconds(600)) {
        ASSERT_EQ(write(master_, frame, n), static_cast<ssize_t>(n));
        usleep(100000);
        transmitter.update();
    }
    EXPECT_FALSE(logged_silent_reconnect());

    usleep(600000);
    transmitter.update();
    EXPECT_TRUE(logged_silent_reconnect());
}

namespace {

void write_telemetry(int fd, const msg::link::Telemetry &telemetry) {
    const std::string payload = telemetry.SerializeAsString();
    uint8_t frame[espnow_protocol::SERIAL_MAX_FRAME];
    const size_t n = espnow_protocol::encode_serial_frame(
        espnow_protocol::MSG_TELEMETRY, reinterpret_cast<const uint8_t *>(payload.data()),
        static_cast<uint8_t>(payload.size()), frame);
    ASSERT_EQ(write(fd, frame, n), static_cast<ssize_t>(n));
}

}  // namespace

std::vector<msg::link::Command> read_commands(const std::vector<uint8_t> &bytes) {
    espnow_protocol::SerialFrameParser parser;
    std::vector<ParsedFrame> frames;
    parser.feed(bytes.data(), bytes.size(), collect_frame, &frames);
    std::vector<msg::link::Command> commands;
    for (const auto &frame : frames) {
        if (frame.type != espnow_protocol::MSG_COMMAND) continue;
        msg::link::Command command;
        EXPECT_TRUE(
            command.ParseFromArray(frame.payload.data(), static_cast<int>(frame.payload.size())));
        commands.push_back(command);
    }
    return commands;
}

TEST_F(EspNowTransmitterPtyTest, TurningSaOnRampsFromStandstill) {
    EspNowTransmitterConfiguration config;
    config.dongle_serial_path = path_;
    config.max_motor_rpm = 1500.0;
    config.max_motor_rpm_per_s = config.max_motor_rpm;
    EspNowTransmitter transmitter(config, nullptr, nullptr);
    ASSERT_TRUE(transmitter.initialize());
    transmitter.enable();

    msg::link::Telemetry telemetry;
    telemetry.set_radio_connected(true);
    telemetry.set_autonomy_enabled(false);
    write_telemetry(master_, telemetry);
    usleep(5000);
    transmitter.update();
    const auto last_sa_off_time = std::chrono::steady_clock::now();
    transmitter.send({0.5, 0.0, 0.5});
    auto commands = read_commands(read_master());
    ASSERT_EQ(commands.size(), 1u);
    EXPECT_FLOAT_EQ(commands[0].channel_a(), 0.0f)
        << "the robot can apply this command before the app hears that SA is on";
    EXPECT_NE(commands[0].channel_b(), 0.0f) << "only the linear command is held at zero";

    telemetry.set_autonomy_enabled(true);
    write_telemetry(master_, telemetry);
    usleep(5000);
    transmitter.update();
    usleep(50000);
    transmitter.send({1.0, 0.0, 0.0});
    const double elapsed_since_sa_off_s =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - last_sa_off_time).count();
    commands = read_commands(read_master());
    ASSERT_EQ(commands.size(), 1u);
    EXPECT_GT(commands[0].channel_a(), 0.0f);
    EXPECT_LE(commands[0].channel_a(), elapsed_since_sa_off_s + 1e-3);
}

TEST_F(EspNowTransmitterPtyTest, ReEnablingWithSaOnRampsFromStandstill) {
    EspNowTransmitterConfiguration config;
    config.dongle_serial_path = path_;
    config.max_motor_rpm = 1500.0;
    config.max_motor_rpm_per_s = config.max_motor_rpm;
    EspNowTransmitter transmitter(config, nullptr, nullptr);
    ASSERT_TRUE(transmitter.initialize());

    msg::link::Telemetry telemetry;
    telemetry.set_radio_connected(true);
    telemetry.set_autonomy_enabled(true);
    write_telemetry(master_, telemetry);
    usleep(5000);
    transmitter.update();

    transmitter.enable();
    transmitter.send({1.0, 0.0, 0.0});
    usleep(50000);
    transmitter.disable();
    transmitter.enable();
    const auto enabled_at = std::chrono::steady_clock::now();
    usleep(50000);
    write_telemetry(master_, telemetry);
    usleep(5000);
    transmitter.update();
    ASSERT_TRUE(transmitter.get_status().autonomy_switch_on);
    transmitter.send({1.0, 0.0, 0.0});
    const double since_enable_s =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - enabled_at).count();
    const auto commands = read_commands(read_master());
    ASSERT_FALSE(commands.empty());
    EXPECT_LE(commands.back().channel_a(), since_enable_s + 1e-3)
        << "the first command after enable must not skip the slew limit";
}

TEST_F(EspNowTransmitterPtyTest, StaleTelemetryWithSaOnKeepsRamping) {
    EspNowTransmitterConfiguration config;
    config.dongle_serial_path = path_;
    config.max_motor_rpm = 1500.0;
    config.max_motor_rpm_per_s = config.max_motor_rpm;
    EspNowTransmitter transmitter(config, nullptr, nullptr);
    ASSERT_TRUE(transmitter.initialize());
    transmitter.enable();

    msg::link::Telemetry telemetry;
    telemetry.set_radio_connected(true);
    telemetry.set_autonomy_enabled(true);
    write_telemetry(master_, telemetry);
    usleep(5000);
    transmitter.update();
    const auto ramp_start = std::chrono::steady_clock::now();
    transmitter.send({1.0, 0.0, 0.0});
    usleep(50000);
    transmitter.send({1.0, 0.0, 0.0});
    auto commands = read_commands(read_master());
    ASSERT_EQ(commands.size(), 2u);
    const float before_dropout = commands.back().channel_a();
    ASSERT_GT(before_dropout, 0.0f);

    usleep(std::chrono::duration_cast<std::chrono::microseconds>(kTelemetryStale).count() + 20000);
    ASSERT_FALSE(transmitter.get_status().autonomy_switch_on);
    transmitter.send({1.0, 0.0, 0.0});
    const double since_ramp_start_s =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - ramp_start).count();
    commands = read_commands(read_master());
    ASSERT_EQ(commands.size(), 1u);
    EXPECT_GT(commands[0].channel_a(), before_dropout);
    EXPECT_LE(commands[0].channel_a(), since_ramp_start_s + 1e-3);
}

TEST(EspNowTelemetryChannelsTest, UndoesTheFirmwareNegationAndTheUpsideDownFlip) {
    msg::link::Telemetry upright;
    upright.set_a_percent(-40.0f);
    upright.set_b_percent(25.0f);
    auto channels = espnow_telemetry_channels(upright);
    EXPECT_NEAR(channels.first_output, 0.4, 1e-6);
    EXPECT_NEAR(channels.second_output, 0.25, 1e-6);

    msg::link::Telemetry flipped = upright;
    flipped.set_a_percent(40.0f);
    flipped.set_is_upside_down(true);
    channels = espnow_telemetry_channels(flipped);
    EXPECT_NEAR(channels.first_output, 0.4, 1e-6);
    EXPECT_NEAR(channels.second_output, 0.25, 1e-6);
}

TEST(EspNowRoundTripTest, RoundTripAcrossClockWrap) {
    EXPECT_EQ(espnow_round_trip_us(1500, 1000), 500);
    EXPECT_EQ(espnow_round_trip_us(5, 0xFFFFFFF0u), 21);
}

TEST_F(EspNowTransmitterPtyTest, NoFeedbackOrSwitchBeforeTelemetry) {
    EspNowTransmitterConfiguration config;
    config.dongle_serial_path = path_;
    EspNowTransmitter transmitter(config, nullptr, nullptr);
    ASSERT_TRUE(transmitter.initialize());

    const char *text = "\nespnow_dongle mac=d8:3b channel=1\n";
    ASSERT_GT(write(master_, text, std::strlen(text)), 0);
    usleep(5000);
    EXPECT_TRUE(transmitter.update().stick_commands.empty());
    const TransmitterStatus status = transmitter.get_status();
    EXPECT_TRUE(status.connected);
    EXPECT_FALSE(status.receiving_channels);
    EXPECT_TRUE(status.has_trainer_autonomy_switch);
    EXPECT_FALSE(status.autonomy_switch_on);
}

TEST_F(EspNowTransmitterPtyTest, FeedbackAndSwitchComeFromTelemetry) {
    EspNowTransmitterConfiguration config;
    config.dongle_serial_path = path_;
    config.reverse_angular_channel = true;
    EspNowTransmitter transmitter(config, nullptr, nullptr);
    ASSERT_TRUE(transmitter.initialize());

    msg::link::Telemetry telemetry;
    telemetry.set_a_percent(-50.0f);
    telemetry.set_b_percent(20.0f);
    telemetry.set_radio_connected(true);
    telemetry.set_autonomy_enabled(true);
    write_telemetry(master_, telemetry);
    usleep(5000);

    const auto processor = make_drive_processor(
        config.drive_processor, {.reverse_angular = config.reverse_angular_channel},
        DiagnosticsLogger::get_logger("espnow_feedback_test"));
    const BodyVelocity expected = processor->to_body_velocity({0.5, 0.2});
    const CommandFeedback feedback = transmitter.update();
    ASSERT_EQ(feedback.stick_commands.count(FrameId::OUR_ROBOT_1), 1u);
    EXPECT_NEAR(feedback.stick_commands.at(FrameId::OUR_ROBOT_1).forward, expected.linear, 1e-6);
    EXPECT_NEAR(feedback.stick_commands.at(FrameId::OUR_ROBOT_1).yaw, expected.angular, 1e-6);
    EXPECT_NEAR(feedback.stick_commands.at(FrameId::OUR_ROBOT_1).forward, 0.5, 1e-6);
    EXPECT_NEAR(feedback.stick_commands.at(FrameId::OUR_ROBOT_1).yaw,
                (config.reverse_angular_channel ? -1.0 : 1.0) * 0.2, 1e-6);
    EXPECT_TRUE(transmitter.get_status().receiving_channels);
    EXPECT_TRUE(transmitter.get_status().autonomy_switch_on);

    telemetry.set_autonomy_enabled(false);
    write_telemetry(master_, telemetry);
    usleep(5000);
    transmitter.update();
    EXPECT_TRUE(transmitter.get_status().receiving_channels);
    EXPECT_FALSE(transmitter.get_status().autonomy_switch_on);

    telemetry.set_autonomy_enabled(true);
    telemetry.set_radio_connected(false);
    write_telemetry(master_, telemetry);
    usleep(5000);
    transmitter.update();
    EXPECT_FALSE(transmitter.get_status().receiving_channels);
    EXPECT_FALSE(transmitter.get_status().autonomy_switch_on);

    usleep(std::chrono::duration_cast<std::chrono::microseconds>(kTelemetryStale).count() + 20000);
    EXPECT_TRUE(transmitter.update().stick_commands.empty());
    EXPECT_FALSE(transmitter.get_status().receiving_channels);
}

}  // namespace auto_battlebot

namespace auto_battlebot {
namespace {

void write_frame_to(int fd, uint8_t type, const void *payload, uint8_t length) {
    uint8_t frame[espnow_protocol::SERIAL_MAX_FRAME];
    const size_t n = espnow_protocol::encode_serial_frame(
        type, static_cast<const uint8_t *>(payload), length, frame);
    ASSERT_EQ(write(fd, frame, n), static_cast<ssize_t>(n));
}

TEST_F(EspNowTransmitterPtyTest, LinkReportCountsTelemetryImuAndSentCommands) {
    EspNowTransmitterConfiguration config;
    config.dongle_serial_path = path_;
    EspNowTransmitter transmitter(config, nullptr, nullptr);
    ASSERT_TRUE(transmitter.initialize());

    msg::link::Telemetry telemetry;
    telemetry.mutable_espnow()->set_espnow_age_ms(7);
    telemetry.mutable_espnow()->set_espnow_seq(3);
    telemetry.set_yaw_rate(90.0f);
    telemetry.mutable_guard()->set_guard_scale(0.48f);
    telemetry.mutable_guard()->set_guard_state(4);
    write_telemetry(master_, telemetry);
    telemetry.set_yaw_rate(std::numeric_limits<float>::quiet_NaN());
    write_telemetry(master_, telemetry);
    usleep(5000);
    transmitter.update();
    transmitter.enable();
    transmitter.send({0.4, 0.0, 0.0});

    const TransmitterLinkReport report = transmitter.link_report();
    EXPECT_EQ(report.telemetry_frames, 2u);
    EXPECT_EQ(report.imu_samples, 1u) << "a NaN yaw rate is not an IMU sample";
    EXPECT_EQ(report.commands_sent, 1u);
    ASSERT_TRUE(report.last_sent);
    EXPECT_DOUBLE_EQ(report.last_sent->forward, 0.4);
    ASSERT_TRUE(report.command_age_ms);
    EXPECT_DOUBLE_EQ(*report.command_age_ms, 7.0);
    ASSERT_TRUE(report.guard_scale);
    EXPECT_NEAR(*report.guard_scale, 0.48, 1e-6);
    EXPECT_EQ(report.guard_state, 4);
    EXPECT_EQ(report.host_protocol_version, espnow_protocol::PROTOCOL_VERSION);
    EXPECT_FALSE(report.firmware) << "no firmware info frame yet";
}

bool warned_commands_unheard() {
    for (const auto &snapshot :
         DiagnosticsLogger::get_logger("espnow_transmitter")->get_snapshots()) {
        if (snapshot.message == "robot sends telemetry but receives no commands") return true;
    }
    return false;
}

class EspNowUnheardCommandsTest : public EspNowTransmitterPtyTest {
   protected:
    bool warns(std::optional<uint32_t> espnow_age_ms, bool send_commands) {
        EspNowTransmitterConfiguration config;
        config.dongle_serial_path = path_;
        EspNowTransmitter transmitter(config, nullptr, nullptr);
        EXPECT_TRUE(transmitter.initialize());
        transmitter.enable();
        DiagnosticsLogger::get_logger("espnow_transmitter")->clear();

        msg::link::LinkStats stats;
        stats.set_robot_known(true);
        const std::string stats_payload = stats.SerializeAsString();
        msg::link::Telemetry telemetry;
        if (espnow_age_ms) telemetry.mutable_espnow()->set_espnow_age_ms(*espnow_age_ms);
        const auto start = std::chrono::steady_clock::now();
        while (std::chrono::steady_clock::now() - start < std::chrono::milliseconds(2300)) {
            write_frame_to(master_, espnow_protocol::MSG_LINK_STATS, stats_payload.data(),
                           static_cast<uint8_t>(stats_payload.size()));
            write_telemetry(master_, telemetry);
            usleep(20000);
            transmitter.update();
            if (send_commands) transmitter.send({0.0, 0.0, 0.0});
            read_master();
        }
        return warned_commands_unheard();
    }
};

TEST_F(EspNowUnheardCommandsTest, WarnsWhenTelemetryFlowsButTheLastCommandIsOld) {
    EXPECT_TRUE(warns(180000, true));
}

TEST_F(EspNowUnheardCommandsTest, WarnsWhenTheRobotNeverHeardACommand) {
    EXPECT_TRUE(warns(std::nullopt, true));
}

TEST_F(EspNowUnheardCommandsTest, QuietWhileCommandsArrive) { EXPECT_FALSE(warns(12, true)); }

TEST_F(EspNowUnheardCommandsTest, QuietWhenTheAppSendsNothing) {
    EXPECT_FALSE(warns(180000, false));
}

TEST_F(EspNowTransmitterPtyTest, FirmwareInfoFrameReachesTheLinkReport) {
    EspNowTransmitterConfiguration config;
    config.dongle_serial_path = path_;
    EspNowTransmitter transmitter(config, nullptr, nullptr);
    ASSERT_TRUE(transmitter.initialize());

    const espnow_protocol::FirmwareInfoPayload info =
        espnow_protocol::make_firmware_info("1a2b3c4d-dirty");
    write_frame_to(master_, espnow_protocol::MSG_FIRMWARE_INFO, &info, sizeof(info));
    usleep(5000);
    transmitter.update();

    const TransmitterLinkReport report = transmitter.link_report();
    ASSERT_TRUE(report.firmware);
    EXPECT_EQ(report.firmware->protocol_version, espnow_protocol::PROTOCOL_VERSION);
    EXPECT_EQ(report.firmware->build, "1a2b3c4d-dirty");
}

TEST(EspNowFirmwareInfoTest, FullLengthBuildNeedsNoTerminator) {
    const auto info = espnow_protocol::make_firmware_info("0123456789abcdefXYZ");
    EXPECT_EQ(decode_firmware_info(info).build, "0123456789abcdef");
    EXPECT_EQ(decode_firmware_info(espnow_protocol::make_firmware_info(nullptr)).build, "");
}

TEST(EspNowYawRateTest, ClockwiseGyroBecomesCounterClockwiseFieldRate) {
    msg::link::Telemetry telemetry;
    telemetry.set_yaw_rate(180.0f);
    ASSERT_TRUE(espnow_yaw_rate_ccw_radps(telemetry));
    EXPECT_NEAR(*espnow_yaw_rate_ccw_radps(telemetry), -std::numbers::pi, 1e-6);
    telemetry.set_is_upside_down(true);
    EXPECT_NEAR(*espnow_yaw_rate_ccw_radps(telemetry), -std::numbers::pi, 1e-6);
    telemetry.set_yaw_rate(std::numeric_limits<float>::quiet_NaN());
    EXPECT_FALSE(espnow_yaw_rate_ccw_radps(telemetry));
}

msg::link::Telemetry gyro_telemetry(uint32_t timestamp_ms, float clockwise_dps) {
    msg::link::Telemetry telemetry;
    telemetry.set_timestamp_ms(timestamp_ms);
    telemetry.set_yaw_rate(clockwise_dps);
    return telemetry;
}

TEST(YawRateSamplerTest, AgesASampleFromTheRobotClockNotItsArrival) {
    YawRateSampler sampler;
    sampler.add(gyro_telemetry(1000, 10.0f), 50.000);
    sampler.add(gyro_telemetry(1010, 20.0f), 50.018);
    const auto samples = sampler.take(50.020);
    ASSERT_EQ(samples.size(), 2u);
    EXPECT_NEAR(samples[0].age_s, 0.020, 1e-9);
    EXPECT_NEAR(samples[1].age_s, 0.010, 1e-9) << "8 ms of link delay belongs to the age";
    EXPECT_NEAR(samples[1].ccw_radps, -20.0 * std::numbers::pi / 180.0, 1e-6);
}

TEST(YawRateSamplerTest, HandsOutEachSampleOnce) {
    YawRateSampler sampler;
    sampler.add(gyro_telemetry(1000, 10.0f), 50.0);
    EXPECT_EQ(sampler.take(50.0).size(), 1u);
    EXPECT_TRUE(sampler.take(50.0).empty());
}

TEST(YawRateSamplerTest, SkipsRepeatedAndMissingReadings) {
    YawRateSampler sampler;
    sampler.add(gyro_telemetry(1000, 10.0f), 50.00);
    sampler.add(gyro_telemetry(1010, 10.0f), 50.01);
    sampler.add(gyro_telemetry(1020, std::numeric_limits<float>::quiet_NaN()), 50.02);
    EXPECT_EQ(sampler.take(50.02).size(), 1u);
    auto same_rate_new_reading = gyro_telemetry(1030, 10.0f);
    same_rate_new_reading.mutable_imu()->set_accel_z(9.8f);
    sampler.add(same_rate_new_reading, 50.03);
    EXPECT_EQ(sampler.take(50.03).size(), 1u);
}

TEST(YawRateSamplerTest, RobotRebootRestartsTheClockMap) {
    YawRateSampler sampler;
    sampler.add(gyro_telemetry(900000, 10.0f), 50.0);
    sampler.add(gyro_telemetry(500, 20.0f), 53.0);
    const auto samples = sampler.take(53.0);
    ASSERT_EQ(samples.size(), 1u)
        << "a reading from before the reboot has no place on the new clock";
    EXPECT_NEAR(samples[0].age_s, 0.0, 1e-9);
}

TEST(YawRateSamplerTest, OffsetFollowsClockDrift) {
    RobotClockOffset clock;
    constexpr double kDrift = 1e-3;
    double robot_s = 0.0;
    double arrival_s = 0.0;
    for (int i = 0; i < 6000; ++i) {
        robot_s = 0.01 * i;
        arrival_s = robot_s * (1.0 + kDrift);
        clock.add(robot_s, arrival_s);
    }
    EXPECT_LE(robot_s + clock.seconds(), arrival_s);
    EXPECT_NEAR(robot_s + clock.seconds(), arrival_s, 0.011)
        << "the minimum looks back at most 10 s";
}

TEST_F(EspNowTransmitterPtyTest, UpdateCarriesTheGyroSamplesOnce) {
    EspNowTransmitterConfiguration config;
    config.dongle_serial_path = path_;
    EspNowTransmitter transmitter(config, nullptr, nullptr);
    ASSERT_TRUE(transmitter.initialize());
    write_telemetry(master_, gyro_telemetry(1000, 90.0f));
    write_telemetry(master_, gyro_telemetry(1010, 45.0f));
    usleep(5000);

    const auto samples = transmitter.update().yaw_rate_samples;
    ASSERT_EQ(samples.size(), 2u);
    EXPECT_NEAR(samples[0].ccw_radps, -std::numbers::pi / 2.0, 1e-6);
    EXPECT_NEAR(samples[0].age_s - samples[1].age_s, 0.010, 1e-9);
    EXPECT_TRUE(transmitter.update().yaw_rate_samples.empty());
}

class RetiredProtocolTest : public EspNowTransmitterPtyTest,
                            public ::testing::WithParamInterface<std::pair<uint8_t, std::string>> {
};

TEST_P(RetiredProtocolTest, HostNamesTheOldSideAtError) {
    const auto &[type, side] = GetParam();
    EspNowTransmitterConfiguration config;
    config.dongle_serial_path = path_;
    EspNowTransmitter transmitter(config, nullptr, nullptr);
    ASSERT_TRUE(transmitter.initialize());
    const auto logger = DiagnosticsLogger::get_logger("espnow_transmitter");
    logger->clear();

    const std::vector<uint8_t> old_payload(18, 0xAB);
    std::string error;
    const auto start = std::chrono::steady_clock::now();
    while (error.empty() && std::chrono::steady_clock::now() - start < std::chrono::seconds(2)) {
        write_frame_to(master_, type, old_payload.data(), static_cast<uint8_t>(old_payload.size()));
        usleep(50000);
        transmitter.update();
        for (const auto &snapshot : logger->get_snapshots()) {
            if (snapshot.subsection == "link" && snapshot.level == DiagnosticLevel::ERROR)
                error = snapshot.message;
        }
    }
    EXPECT_EQ(error, side + " firmware uses the retired link protocol, reflash it");
    EXPECT_EQ(transmitter.link_report().telemetry_frames, 0u);
}

INSTANTIATE_TEST_SUITE_P(
    OldPeers, RetiredProtocolTest,
    ::testing::Values(std::pair<uint8_t, std::string>{espnow_protocol::MSG_RETIRED_02, "robot"},
                      std::pair<uint8_t, std::string>{espnow_protocol::MSG_RETIRED_04, "dongle"}));

TEST_F(EspNowTransmitterPtyTest, TruncatedTelemetryIsNotCounted) {
    EspNowTransmitterConfiguration config;
    config.dongle_serial_path = path_;
    EspNowTransmitter transmitter(config, nullptr, nullptr);
    ASSERT_TRUE(transmitter.initialize());
    msg::link::Telemetry telemetry;
    telemetry.set_a_percent(50.0f);
    const std::string payload = telemetry.SerializeAsString();
    write_frame_to(master_, espnow_protocol::MSG_TELEMETRY, payload.data(),
                   static_cast<uint8_t>(payload.size() - 1));
    usleep(5000);
    transmitter.update();
    EXPECT_EQ(transmitter.link_report().telemetry_frames, 0u);
}

}  // namespace
}  // namespace auto_battlebot
