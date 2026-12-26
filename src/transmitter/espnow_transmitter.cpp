#include "transmitter/espnow_transmitter.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <numbers>
#include <vector>

#include "diagnostics_logger/diagnostics_logger.hpp"
#include "foxglove_adapters/json_schemas.hpp"

namespace auto_battlebot {
namespace {
constexpr auto kDongleLinkStatsPeriod = std::chrono::milliseconds(100);
constexpr auto kDongleSilence = 5 * kDongleLinkStatsPeriod;
constexpr auto kHealthPeriod = std::chrono::seconds(1);
constexpr const char *kTopic = "/robot/espnow_telemetry";

void append_key(std::string &json, const char *key) {
    if (json.size() > 1) json += ',';
    json += '"';
    json += key;
    json += "\":";
}

void append_number(std::string &json, const char *key, double value) {
    append_key(json, key);
    if (!std::isfinite(value)) {
        json += "null";
        return;
    }
    char buffer[32];
    std::snprintf(buffer, sizeof(buffer), "%.9g", value);
    json += buffer;
}

void append_integer(std::string &json, const char *key, int64_t value) {
    append_key(json, key);
    json += std::to_string(value);
}

void append_bool(std::string &json, const char *key, bool value) {
    append_key(json, key);
    json += value ? "true" : "false";
}

void append_null(std::string &json, const char *key) {
    append_key(json, key);
    json += "null";
}

}  // namespace

uint32_t espnow_monotonic_us() {
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return static_cast<uint32_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(now).count());
}

std::string to_espnow_telemetry_json(const espnow_protocol::TelemetryPayload &t,
                                     uint64_t host_receive_ns,
                                     std::optional<int64_t> round_trip_us) {
    std::string json = "{";
    append_integer(json, "host_receive_ns", static_cast<int64_t>(host_receive_ns));
    append_integer(json, "timestamp_ms", t.timestamp_ms);
    append_integer(json, "loop_us", t.loop_us);
    append_number(json, "a_percent", t.a_percent);
    append_number(json, "b_percent", t.b_percent);
    append_number(json, "left_cmd", t.left_cmd);
    append_number(json, "right_cmd", t.right_cmd);
    append_number(json, "accel_x", t.accel_x);
    append_number(json, "accel_y", t.accel_y);
    append_number(json, "accel_z", t.accel_z);
    append_number(json, "orientation_x", t.orientation_x);
    append_number(json, "orientation_y", t.orientation_y);
    append_number(json, "orientation_z", t.orientation_z);
    append_number(json, "pid_setpoint", t.pid_setpoint);
    append_number(json, "pid_output", t.pid_output);
    append_number(json, "vbat", t.pack_volts);
    append_number(json, "ibat", t.pack_amps_discharge);
    append_number(json, "yaw_rate", t.yaw_rate_cw_dps);
    append_number(json, "yaw_rate_cmd", t.yaw_rate_cmd_cw_dps);
    append_number(json, "linear_accel_x", t.linear_accel_x_mps2);
    append_number(json, "linear_accel_y", t.linear_accel_y_mps2);
    append_number(json, "linear_accel_z", t.linear_accel_z_mps2);
    append_number(json, "gyro_x", t.gyro_x_dps);
    append_number(json, "gyro_y", t.gyro_y_dps);
    append_integer(json, "imu_calib_sys", (t.imu_calib_stat >> 6) & 0x03);
    append_integer(json, "imu_calib_gyro", (t.imu_calib_stat >> 4) & 0x03);
    append_integer(json, "imu_calib_accel", (t.imu_calib_stat >> 2) & 0x03);
    append_integer(json, "imu_calib_mag", t.imu_calib_stat & 0x03);
    append_bool(json, "radio_connected", t.radio_connected != 0);
    append_bool(json, "armed", t.armed != 0);
    append_bool(json, "autonomy_enabled", t.autonomy_switch_sa != 0);
    append_bool(json, "button_state", t.button_state != 0);
    append_integer(json, "flip_switch", t.flip_switch);
    append_bool(json, "is_upside_down", t.is_upside_down != 0);
    append_bool(json, "espnow_active", t.espnow_driving != 0);
    append_integer(json, "espnow_channel", t.espnow_channel);
    if (t.espnow_age_ms == UINT32_MAX) {
        append_null(json, "espnow_age_ms");
    } else {
        append_integer(json, "espnow_age_ms", t.espnow_age_ms);
    }
    append_integer(json, "espnow_seq", t.espnow_seq);
    append_integer(json, "jetson_tx_us", t.jetson_tx_us);
    append_integer(json, "espnow_lq", t.espnow_lq);
    append_integer(json, "telemetry_seq", t.telemetry_seq);
    append_number(json, "motor_rise_left", t.motor_rise_left_c);
    append_number(json, "motor_rise_right", t.motor_rise_right_c);
    append_number(json, "motor_speed_left", t.motor_speed_left_rad_s);
    append_number(json, "motor_speed_right", t.motor_speed_right_rad_s);
    append_number(json, "motor_amps_left", t.motor_amps_est_left);
    append_number(json, "motor_amps_right", t.motor_amps_est_right);
    append_number(json, "guard_scale", t.guard_scale);
    append_number(json, "guard_gain", t.guard_shunt_gain);
    append_integer(json, "guard_state", t.guard_state);
    append_integer(json, "guard_sensors", t.guard_sensors);
    append_integer(json, "stall_flags", t.stall_flags);
    append_integer(json, "erpm_crc_errors", t.erpm_crc_errors);
    if (round_trip_us) {
        append_integer(json, "round_trip_us", *round_trip_us);
    } else {
        append_null(json, "round_trip_us");
    }
    json += '}';
    return json;
}

EspNowTransmitter::EspNowTransmitter(const EspNowTransmitterConfiguration &config,
                                     std::shared_ptr<VizSink> sink,
                                     std::shared_ptr<McapRecorder> mcap_recorder)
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
      telemetry_channel_(kTopic, "json",
                         VizSchema::jsonschema(foxglove_adapters::kEspNowTelemetrySchemaName,
                                               foxglove_adapters::kEspNowTelemetrySchema),
                         false, std::move(sink), std::move(mcap_recorder)) {
    if (config_.max_motor_rpm_per_s && config_.max_motor_rpm > 0.0) {
        max_normalized_linear_rate_per_s_ = *config_.max_motor_rpm_per_s / config_.max_motor_rpm;
    }
}

bool EspNowTransmitter::initialize() { return reconnect_if_needed(); }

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
    const bool receiving = fresh && latest_telemetry_->radio_connected != 0;
    return {.connected = connected,
            .receiving_channels = receiving,
            .has_trainer_autonomy_switch = true,
            .autonomy_switch_on = receiving && latest_telemetry_->autonomy_switch_sa != 0};
}

DriveProcessorInterface::Channels espnow_telemetry_channels(
    const espnow_protocol::TelemetryPayload &telemetry) {
    const double a_percent = telemetry.is_upside_down ? -telemetry.a_percent : telemetry.a_percent;
    return {.first_output = -a_percent / 100.0, .second_output = telemetry.b_percent / 100.0};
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
    const espnow_protocol::CommandPayload payload{
        ++seq_,
        espnow_monotonic_us(),
        static_cast<float>(channels.first_output),
        static_cast<float>(channels.second_output),
    };
    if (!write_frame(espnow_protocol::MSG_COMMAND, &payload, sizeof(payload))) {
        logger_->warning("dongle_write_failed", {{"seq", static_cast<int>(payload.seq)}});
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
    if (!get_status().autonomy_switch_on) {
        prev_linear_command_ = 0.0;
        last_send_time_ = now;
        return linear_command;
    }
    if (!last_send_time_) {
        last_send_time_ = now;
        return prev_linear_command_;
    }

    const double dt = std::chrono::duration<double>(now - *last_send_time_).count();
    last_send_time_ = now;
    if (dt <= 0.0) return linear_command;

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
            if (length != sizeof(espnow_protocol::LinkStatsPayload)) return;
            espnow_protocol::LinkStatsPayload stats;
            std::memcpy(&stats, payload, sizeof(stats));
            link_stats_ = stats;
            break;
        }
        case espnow_protocol::MSG_TELEMETRY: {
            if (length != sizeof(espnow_protocol::TelemetryPayload)) return;
            espnow_protocol::TelemetryPayload telemetry;
            std::memcpy(&telemetry, payload, sizeof(telemetry));
            handle_telemetry(telemetry);
            break;
        }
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

std::optional<double> espnow_yaw_rate_ccw_radps(
    const espnow_protocol::TelemetryPayload &telemetry) {
    if (!std::isfinite(telemetry.yaw_rate_cw_dps)) return std::nullopt;
    const double cw_radps = telemetry.yaw_rate_cw_dps * std::numbers::pi / 180.0;
    return telemetry.is_upside_down ? cw_radps : -cw_radps;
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
        if (latest_telemetry_->espnow_age_ms != UINT32_MAX) {
            report.command_age_ms = static_cast<double>(latest_telemetry_->espnow_age_ms);
        }
        if (std::isfinite(latest_telemetry_->guard_scale)) {
            report.guard_scale = static_cast<double>(latest_telemetry_->guard_scale);
        }
        report.guard_state = latest_telemetry_->guard_state;
        report.imu_yaw_rate_ccw_radps = espnow_yaw_rate_ccw_radps(*latest_telemetry_);
    }
    return report;
}

void EspNowTransmitter::handle_telemetry(const espnow_protocol::TelemetryPayload &telemetry) {
    telemetry_frames_++;
    if (std::isfinite(telemetry.yaw_rate_cw_dps)) imu_samples_++;
    latest_telemetry_ = telemetry;
    latest_telemetry_time_ = std::chrono::steady_clock::now();
    std::optional<int64_t> round_trip_us;
    if (telemetry.espnow_age_ms != UINT32_MAX && telemetry.espnow_seq != 0) {
        const int64_t sample = espnow_round_trip_us(espnow_monotonic_us(), telemetry.jetson_tx_us);
        round_trip_us = sample;
        if (!min_round_trip_us_since_health_log_ || sample < *min_round_trip_us_since_health_log_)
            min_round_trip_us_since_health_log_ = sample;
    }
    const uint64_t now_ns = mcap_log_time_ns();
    telemetry_channel_.log(to_espnow_telemetry_json(telemetry, now_ns, round_trip_us), now_ns);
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
        data["channel"] = static_cast<int>(link_stats_->channel);
        data["robot_known"] = static_cast<int>(link_stats_->robot_known);
        data["sent"] = static_cast<int>(link_stats_->sent);
        data["failed"] = static_cast<int>(link_stats_->failed);
        data["last_send_us"] = static_cast<int>(link_stats_->last_unicast_rtt_us);
        if (link_stats_at_last_log_) {
            const uint32_t sent = link_stats_->sent - link_stats_at_last_log_->sent;
            const uint32_t acked = link_stats_->acked - link_stats_at_last_log_->acked;
            ack_percent_.reset();
            if (sent > 0) ack_percent_ = 100.0 * acked / sent;
            data["ack_percent"] = ack_percent_.value_or(0.0);
        }
        link_stats_at_last_log_ = link_stats_;
    }

    if (!dongle_.is_open()) {
        logger_->warning("link", data, "dongle not open at " + config_.dongle_serial_path);
    } else if (!link_stats_ || link_stats_->robot_known == 0) {
        logger_->warning("link", data, "dongle has not heard the robot");
    } else if (sent_for_a_whole_period && robot_ignored_commands_for(elapsed_s)) {
        logger_->warning("link", data, "robot sends telemetry but receives no commands");
    } else {
        logger_->info("link", data);
    }
}

bool EspNowTransmitter::reconnect_if_needed() {
    const auto now = std::chrono::steady_clock::now();

    if (dongle_.is_open()) {
        if (now - last_dongle_frame_time_ < kDongleSilence) return true;
        if (now < next_reconnect_attempt_) return true;
        const auto silent_ms =
            std::chrono::duration_cast<std::chrono::milliseconds>(now - last_dongle_frame_time_)
                .count();
        logger_->warning("dongle_silent_reconnecting",
                         {{"silent_ms", static_cast<int>(silent_ms)}});
        dongle_.close();
    }

    if (now < next_reconnect_attempt_) return false;
    next_reconnect_attempt_ =
        now + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                  std::chrono::duration<double>(config_.reconnect_interval_s));

    if (!dongle_.open(config_.dongle_serial_path)) {
        logger_->debug("dongle_not_found", {{"path", config_.dongle_serial_path}});
        return false;
    }
    logger_->info("dongle_opened", {{"path", config_.dongle_serial_path}});
    last_dongle_frame_time_ = now;
    parser_ = espnow_protocol::SerialFrameParser();
    link_stats_.reset();
    link_stats_at_last_log_.reset();
    return true;
}

bool EspNowTransmitter::write_frame(uint8_t type, const void *payload, uint8_t length) {
    uint8_t frame[espnow_protocol::SERIAL_MAX_FRAME];
    const size_t size = espnow_protocol::encode_serial_frame(
        type, static_cast<const uint8_t *>(payload), length, frame);
    return dongle_.write(frame, size);
}

}  // namespace auto_battlebot
