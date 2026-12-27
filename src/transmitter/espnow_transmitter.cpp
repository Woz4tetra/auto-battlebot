#include "transmitter/espnow_transmitter.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <numbers>
#include <vector>

#include "diagnostics_logger/diagnostics_logger.hpp"
#include "msg/proto_schema.hpp"

namespace auto_battlebot {
namespace {
constexpr auto kDongleLinkStatsPeriod = std::chrono::milliseconds(100);
constexpr auto kDongleSilence = 5 * kDongleLinkStatsPeriod;
constexpr auto kHealthPeriod = std::chrono::seconds(1);
constexpr const char *kTopic = "/robot/espnow_telemetry";

constexpr const char *kRetiredRobotProtocol =
    "robot firmware uses the retired link protocol, reflash it";
constexpr const char *kRetiredDongleProtocol =
    "dongle firmware uses the retired link protocol, reflash it";
}  // namespace

uint32_t espnow_monotonic_us() {
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return static_cast<uint32_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(now).count());
}

EspNowTransmitter::EspNowTransmitter(const EspNowTransmitterConfiguration &config,
                                     std::shared_ptr<VizSink> sink,
                                     std::shared_ptr<McapRecorder> mcap_recorder,
                                     PortOpener open_port)
    : config_(config),
      logger_(DiagnosticsLogger::get_logger("espnow_transmitter")),
      processor_(make_drive_processor(config.drive_processor,
                                      {
                                          .zero_deadzone_percent = config.zero_deadzone_percent,
                                          .lifted_deadzone_percent = config.lifted_deadzone_percent,
                                          .reverse_linear = config.reverse_linear_channel,
                                          .reverse_angular = config.reverse_angular_channel,
                                      },
                                      logger_)),
      telemetry_channel_(kTopic, "protobuf", proto_schema<msg::RobotTelemetry>(), false,
                         std::move(sink), std::move(mcap_recorder)),
      dongle_([open_port = std::move(open_port), path = config.dongle_serial_path] {
          return open_port(path);
      }) {
    if (config_.max_motor_rpm_per_s && config_.max_motor_rpm > 0.0) {
        max_normalized_linear_rate_per_s_ = *config_.max_motor_rpm_per_s / config_.max_motor_rpm;
    }
}

std::shared_ptr<SerialPort> EspNowTransmitter::open_dongle(const std::string &path) {
    auto port = std::make_shared<SerialPort>();
    port->open(path);
    return port;
}

bool EspNowTransmitter::initialize() {
    schedule_next_reconnect();
    return finish_opening(dongle_.open_and_wait());
}

CommandFeedback EspNowTransmitter::update() {
    reconnect_if_needed();
    if (dongle_.is_open()) {
        const std::vector<uint8_t> bytes = dongle_.read_available();
        if (!bytes.empty()) parser_.feed(bytes.data(), bytes.size(), on_frame, this);
    }
    log_health();

    if (!latest_telemetry_ ||
        std::chrono::steady_clock::now() - latest_telemetry_time_ > kTelemetryStale) {
        return {};
    }
    const BodyVelocity body =
        processor_->to_body_velocity(espnow_telemetry_channels(*latest_telemetry_));
    CommandFeedback feedback;
    feedback.stick_commands[FrameId::OUR_ROBOT_1] = {
        .forward = body.linear,
        .lateral = 0.0,
        .yaw = body.angular,
    };
    return feedback;
}

TransmitterStatus EspNowTransmitter::get_status() const {
    const bool connected = dongle_.is_open();
    const bool fresh = connected && latest_telemetry_ &&
                       std::chrono::steady_clock::now() - latest_telemetry_time_ <= kTelemetryStale;
    const bool receiving = fresh && latest_telemetry_->radio_connected();
    return {.connected = connected,
            .receiving_channels = receiving,
            .has_trainer_autonomy_switch = true,
            .autonomy_switch_on = receiving && latest_telemetry_->autonomy_enabled()};
}

DriveProcessorInterface::Channels espnow_telemetry_channels(const msg::link::Telemetry &telemetry) {
    const double a_percent =
        telemetry.is_upside_down() ? -telemetry.a_percent() : telemetry.a_percent();
    return {.first_output = -a_percent / 100.0, .second_output = telemetry.b_percent() / 100.0};
}

int64_t espnow_round_trip_us(uint32_t now_us, uint32_t jetson_tx_us) {
    return static_cast<int64_t>(static_cast<uint32_t>(now_us - jetson_tx_us));
}

void EspNowTransmitter::send(StickCommand command) {
    reconnect_if_needed();
    if (!dongle_.is_open() || !enabled_) return;

    command.forward = limit_linear_acceleration(command.forward);
    last_sent_ = command;
    const auto channels = processor_->process(command);
    msg::link::Command payload;
    payload.set_seq(++seq_);
    payload.set_jetson_tx_us(espnow_monotonic_us());
    payload.set_channel_a(static_cast<float>(channels.first_output));
    payload.set_channel_b(static_cast<float>(channels.second_output));
    if (!write_command(payload)) {
        logger_->warning("dongle_write_failed", {{"seq", static_cast<int>(payload.seq())}});
        dongle_.close();
        next_reconnect_attempt_ = std::chrono::steady_clock::now();
        return;
    }
    ++commands_sent_;
}

void EspNowTransmitter::disable() {
    enabled_ = false;
    prev_linear_command_ = 0.0;
    last_send_time_.reset();
}

double EspNowTransmitter::limit_linear_acceleration(double linear_command) {
    if (max_normalized_linear_rate_per_s_ <= 0.0) return linear_command;

    const auto now = std::chrono::steady_clock::now();
    const bool robot_accepts_commands = latest_telemetry_ && latest_telemetry_->radio_connected() &&
                                        latest_telemetry_->autonomy_enabled();
    if (!robot_accepts_commands || !last_send_time_) {
        prev_linear_command_ = 0.0;
        last_send_time_ = now;
        return prev_linear_command_;
    }

    const double dt = std::chrono::duration<double>(now - *last_send_time_).count();
    last_send_time_ = now;
    if (dt <= 0.0) return prev_linear_command_;

    const double max_delta = max_normalized_linear_rate_per_s_ * dt;
    prev_linear_command_ = std::clamp(linear_command, prev_linear_command_ - max_delta,
                                      prev_linear_command_ + max_delta);
    return prev_linear_command_;
}

void EspNowTransmitter::on_frame(void *context, uint8_t type, const uint8_t *payload,
                                 uint8_t length) {
    static_cast<EspNowTransmitter *>(context)->handle_frame(type, payload, length);
}

void EspNowTransmitter::handle_frame(uint8_t type, const uint8_t *payload, uint8_t length) {
    last_dongle_frame_time_ = std::chrono::steady_clock::now();
    switch (type) {
        case espnow_protocol::MSG_LINK_STATS: {
            msg::link::LinkStats stats;
            if (!stats.ParseFromArray(payload, length)) {
                ++undecodable_frames_;
                return;
            }
            link_stats_ = stats;
            break;
        }
        case espnow_protocol::MSG_TELEMETRY: {
            msg::link::Telemetry telemetry;
            if (!telemetry.ParseFromArray(payload, length)) {
                ++undecodable_frames_;
                return;
            }
            handle_telemetry(telemetry);
            break;
        }
        case espnow_protocol::MSG_RETIRED_01:
        case espnow_protocol::MSG_RETIRED_02:
        case espnow_protocol::MSG_RETIRED_03:
            ++retired_robot_frames_since_health_log_;
            break;
        case espnow_protocol::MSG_RETIRED_04:
            ++retired_dongle_frames_since_health_log_;
            break;
        case espnow_protocol::MSG_FIRMWARE_INFO: {
            if (length != sizeof(espnow_protocol::FirmwareInfoPayload)) return;
            espnow_protocol::FirmwareInfoPayload info;
            std::memcpy(&info, payload, sizeof(info));
            handle_firmware_info(info);
            break;
        }
        default:
            break;
    }
}

FirmwareInfo decode_firmware_info(const espnow_protocol::FirmwareInfoPayload &info) {
    return {.protocol_version = info.protocol_version,
            .build = std::string(info.build, strnlen(info.build, sizeof(info.build)))};
}

std::optional<double> espnow_yaw_rate_ccw_radps(const msg::link::Telemetry &telemetry) {
    if (!std::isfinite(telemetry.yaw_rate())) return std::nullopt;
    const double cw_radps = telemetry.yaw_rate() * std::numbers::pi / 180.0;
    return telemetry.is_upside_down() ? cw_radps : -cw_radps;
}

void EspNowTransmitter::handle_firmware_info(const espnow_protocol::FirmwareInfoPayload &info) {
    const FirmwareInfo decoded = decode_firmware_info(info);
    const bool changed = !firmware_ || firmware_->protocol_version != decoded.protocol_version ||
                         firmware_->build != decoded.build;
    firmware_ = decoded;
    if (!changed) return;
    const DiagnosticsData data{
        {"protocol_version", static_cast<int>(decoded.protocol_version)},
        {"host_protocol_version", static_cast<int>(espnow_protocol::PROTOCOL_VERSION)},
        {"build", decoded.build}};
    if (decoded.protocol_version != espnow_protocol::PROTOCOL_VERSION) {
        logger_->error("firmware", data, "robot firmware speaks a different ESP-NOW protocol");
    } else {
        logger_->info("firmware", data);
    }
}

TransmitterLinkReport EspNowTransmitter::link_report() const {
    TransmitterLinkReport report;
    report.links = {MonitorLink::TRANSMIT, MonitorLink::ESPNOW, MonitorLink::IMU};
    report.commands_sent = commands_sent_;
    report.telemetry_frames = telemetry_frames_;
    report.imu_samples = imu_samples_;
    report.ack_percent = ack_percent_;
    report.last_sent = last_sent_;
    report.firmware = firmware_;
    report.host_protocol_version = espnow_protocol::PROTOCOL_VERSION;
    const bool fresh = latest_telemetry_ &&
                       std::chrono::steady_clock::now() - latest_telemetry_time_ <= kTelemetryStale;
    if (fresh) {
        if (latest_telemetry_->espnow().has_espnow_age_ms()) {
            report.command_age_ms =
                static_cast<double>(latest_telemetry_->espnow().espnow_age_ms());
        }
        if (latest_telemetry_->has_guard()) {
            const msg::link::MotorGuard &guard = latest_telemetry_->guard();
            if (std::isfinite(guard.guard_scale())) report.guard_scale = guard.guard_scale();
            report.guard_state = static_cast<int>(guard.guard_state());
        }
        report.imu_yaw_rate_ccw_radps = espnow_yaw_rate_ccw_radps(*latest_telemetry_);
    }
    return report;
}

void EspNowTransmitter::handle_telemetry(const msg::link::Telemetry &telemetry) {
    telemetry_frames_++;
    if (std::isfinite(telemetry.yaw_rate())) imu_samples_++;
    latest_telemetry_ = telemetry;
    latest_telemetry_time_ = std::chrono::steady_clock::now();
    std::optional<int64_t> round_trip_us;
    if (telemetry.espnow().has_espnow_age_ms() && telemetry.espnow().espnow_seq() != 0) {
        const int64_t sample =
            espnow_round_trip_us(espnow_monotonic_us(), telemetry.espnow().jetson_tx_us());
        round_trip_us = sample;
        if (!min_round_trip_us_since_health_log_ || sample < *min_round_trip_us_since_health_log_)
            min_round_trip_us_since_health_log_ = sample;
    }
    const uint64_t now_ns = mcap_log_time_ns();
    recorded_telemetry_.Clear();
    *recorded_telemetry_.mutable_robot() = telemetry;
    recorded_telemetry_.set_host_receive_ns(static_cast<int64_t>(now_ns));
    recorded_telemetry_.set_transport(msg::TELEMETRY_TRANSPORT_ESPNOW);
    if (round_trip_us) recorded_telemetry_.set_round_trip_us(*round_trip_us);
    telemetry_channel_.log_proto(recorded_telemetry_, now_ns);
}

bool EspNowTransmitter::robot_ignored_commands_for(double seconds) const {
    if (std::chrono::steady_clock::now() - latest_telemetry_time_ > kTelemetryStale) return false;
    const std::optional<double> command_age_ms = link_report().command_age_ms;
    return !command_age_ms || *command_age_ms > seconds * 1000.0;
}

void EspNowTransmitter::log_health() {
    const auto now = std::chrono::steady_clock::now();
    if (now - last_health_log_ < kHealthPeriod) return;
    const double elapsed_s = last_health_log_ == std::chrono::steady_clock::time_point{}
                                 ? 0.0
                                 : std::chrono::duration<double>(now - last_health_log_).count();
    last_health_log_ = now;

    DiagnosticsData data;
    data["dongle_open"] = static_cast<int>(dongle_.is_open());
    data["crc_errors"] = static_cast<int>(parser_.crc_errors());
    data["telemetry_per_second"] =
        elapsed_s > 0.0
            ? static_cast<double>(telemetry_frames_ - telemetry_frames_at_last_log_) / elapsed_s
            : 0.0;
    telemetry_frames_at_last_log_ = telemetry_frames_;
    const bool sent_in_period = commands_sent_ > commands_sent_at_last_log_;
    commands_sent_at_last_log_ = commands_sent_;
    const bool sent_for_a_whole_period = sent_in_period && sent_in_last_health_period_;
    sent_in_last_health_period_ = sent_in_period;
    if (min_round_trip_us_since_health_log_)
        data["min_round_trip_us"] = static_cast<int>(*min_round_trip_us_since_health_log_);
    min_round_trip_us_since_health_log_.reset();
    if (link_stats_) {
        data["channel"] = static_cast<int>(link_stats_->channel());
        data["robot_known"] = static_cast<int>(link_stats_->robot_known());
        data["sent"] = static_cast<int>(link_stats_->sent());
        data["failed"] = static_cast<int>(link_stats_->failed());
        data["last_send_us"] = static_cast<int>(link_stats_->last_rtt_us());
        if (link_stats_at_last_log_) {
            const uint32_t sent = link_stats_->sent() - link_stats_at_last_log_->sent();
            const uint32_t acked = link_stats_->acked() - link_stats_at_last_log_->acked();
            ack_percent_.reset();
            if (sent > 0) ack_percent_ = 100.0 * acked / sent;
            data["ack_percent"] = ack_percent_.value_or(0.0);
        }
        link_stats_at_last_log_ = link_stats_;
    }

    data["undecodable_frames"] = static_cast<int>(undecodable_frames_);
    data["retired_robot_frames"] = static_cast<int>(retired_robot_frames_since_health_log_);
    data["retired_dongle_frames"] = static_cast<int>(retired_dongle_frames_since_health_log_);

    if (!dongle_.is_open()) {
        logger_->warning("link", data, "dongle not open at " + config_.dongle_serial_path);
    } else if (retired_dongle_frames_since_health_log_ > 0) {
        logger_->error("link", data, kRetiredDongleProtocol);
    } else if (retired_robot_frames_since_health_log_ > 0) {
        logger_->error("link", data, kRetiredRobotProtocol);
    } else if (!link_stats_ || !link_stats_->robot_known()) {
        logger_->warning("link", data, "dongle has not heard the robot");
    } else if (sent_for_a_whole_period && robot_ignored_commands_for(elapsed_s)) {
        logger_->warning("link", data, "robot sends telemetry but receives no commands");
    } else {
        logger_->info("link", data);
    }
    retired_robot_frames_since_health_log_ = 0;
    retired_dongle_frames_since_health_log_ = 0;
}

void EspNowTransmitter::reconnect_if_needed() {
    if (dongle_.reopening()) {
        if (const auto opened = dongle_.take_reopen_result()) finish_opening(*opened);
        return;
    }

    const auto now = std::chrono::steady_clock::now();
    if (now < next_reconnect_attempt_) return;
    if (dongle_.is_open()) {
        if (now - last_dongle_frame_time_ < kDongleSilence) return;
        const auto silent_ms =
            std::chrono::duration_cast<std::chrono::milliseconds>(now - last_dongle_frame_time_)
                .count();
        logger_->warning("dongle_silent_reconnecting",
                         {{"silent_ms", static_cast<int>(silent_ms)}});
    }
    schedule_next_reconnect();
    dongle_.start_reopening();
}

void EspNowTransmitter::schedule_next_reconnect() {
    next_reconnect_attempt_ = std::chrono::steady_clock::now() +
                              std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                  std::chrono::duration<double>(config_.reconnect_interval_s));
}

bool EspNowTransmitter::finish_opening(bool opened) {
    if (!opened) {
        logger_->debug("dongle_not_found", {{"path", config_.dongle_serial_path}});
        return false;
    }
    if (!dongle_.write(espnow_protocol::SERIAL_PARSER_FLUSH,
                       sizeof(espnow_protocol::SERIAL_PARSER_FLUSH))) {
        logger_->warning("dongle_flush_failed", {{"path", config_.dongle_serial_path}});
        dongle_.close();
        next_reconnect_attempt_ = std::chrono::steady_clock::now();
        return false;
    }
    logger_->info("dongle_opened", {{"path", config_.dongle_serial_path}});
    last_dongle_frame_time_ = std::chrono::steady_clock::now();
    parser_ = espnow_protocol::SerialFrameParser();
    link_stats_.reset();
    link_stats_at_last_log_.reset();
    return true;
}

bool EspNowTransmitter::write_command(const msg::link::Command &command) {
    std::array<uint8_t, espnow_protocol::AIR_MAX_PAYLOAD> payload;
    const size_t length = command.ByteSizeLong();
    if (!command.SerializeToArray(payload.data(), static_cast<int>(payload.size()))) return false;
    uint8_t frame[espnow_protocol::SERIAL_MAX_FRAME];
    const size_t size = espnow_protocol::encode_serial_frame(
        espnow_protocol::MSG_COMMAND, payload.data(), static_cast<uint8_t>(length), frame);
    return dongle_.write(frame, size);
}

}  // namespace auto_battlebot
