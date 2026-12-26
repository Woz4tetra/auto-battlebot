#include "transmitter/opentx_transmitter.hpp"

#include <algorithm>
#include <chrono>
#include <string>

namespace auto_battlebot {
static bool trainer_mixed_in(int trainer_raw) { return trainer_raw >= 0; }

namespace {
constexpr auto kReconnectInterval = std::chrono::seconds(1);
constexpr int kOpenTxRawChannelMax = 1000;
constexpr int kOpenTxTrainerOutputMax = 500;
}  // namespace

OpenTxTransmitter::OpenTxTransmitter(const OpenTxTransmitterConfiguration& config,
                                     std::shared_ptr<ClockInterface> clock,
                                     DeviceFinder find_device)
    : config_(config),
      logger_(DiagnosticsLogger::get_logger("opentx_transmitter")),
      clock_(std::move(clock)),
      processor_(make_drive_processor(config.drive_processor,
                                      {
                                          .zero_deadzone_percent = config.zero_deadzone_percent,
                                          .lifted_deadzone_percent = config.lifted_deadzone_percent,
                                          .reverse_linear = config.reverse_linear_channel,
                                          .reverse_angular = config.reverse_angular_channel,
                                      },
                                      logger_)),
      find_device_(std::move(find_device)),
      serial_([this] { return find_and_open_handset(); }) {
    if (config_.max_motor_rpm_per_s && config_.max_motor_rpm > 0.0) {
        max_normalized_linear_rate_per_s_ = *config_.max_motor_rpm_per_s / config_.max_motor_rpm;
    }
}

bool OpenTxTransmitter::initialize() {
    next_reconnect_attempt_ = std::chrono::steady_clock::now() + kReconnectInterval;
    return finish_opening(serial_.open_and_wait());
}

std::shared_ptr<SerialPort> OpenTxTransmitter::find_and_open_handset() const {
    const auto device = find_device_();
    if (!device) {
        logger_->warning(
            "device_not_found",
            {{"message", "No OpenTX USB serial device found (VID=0x0483, PID=0x5740)"}});
        return nullptr;
    }
    auto port = std::make_shared<SerialPort>();
    if (!port->open(*device)) {
        logger_->warning("open_failed", {{"path", *device}});
        return nullptr;
    }
    logger_->info("initialized", {{"device", *device}});
    return port;
}

bool OpenTxTransmitter::finish_opening(bool opened) {
    if (!opened) return false;
    serial_.write("telemetry on\r\n");
    serial_.write("channels on\r\n");
    last_channel_time_ = std::chrono::steady_clock::now();
    return true;
}

CommandFeedback OpenTxTransmitter::update() {
    reconnect_if_needed();
    if (!serial_.is_open()) return {};

    auto bytes = serial_.read_available();
    if (bytes.empty()) return {};

    auto crsf_results = crsf_parser_.parse(bytes);
    for (const auto& [packet, error] : crsf_results) {
        if (!packet) continue;

        std::visit([&](const auto& pkt) { handle_packet(pkt); }, *packet);
    }

    process_channel_updates(bytes);
    log_switch_states();

    if (!latest_channels_) return {};

    constexpr double kChannelScale = 1.0 / kOpenTxRawChannelMax;
    const double angular_readback_sign = config_.invert_angular_channel_readback ? -1.0 : 1.0;

    const auto body = processor_->to_body_velocity({
        .first_output = get_channel_value(config_.linear_channel) * kChannelScale,
        .second_output =
            get_channel_value(config_.angular_channel) * kChannelScale * angular_readback_sign,
    });

    CommandFeedback feedback;
    feedback.stick_commands[FrameId::OUR_ROBOT_1] = {
        .forward = body.linear,
        .lateral = 0.0,
        .yaw = body.angular,
    };
    return feedback;
}

void OpenTxTransmitter::enable() { enabled_ = true; }

void OpenTxTransmitter::disable() {
    enabled_ = false;
    prev_linear_command_ = 0.0;
    last_send_time_.reset();
}

void OpenTxTransmitter::send(StickCommand command) {
    reconnect_if_needed();
    if (!serial_.is_open() || !enabled_) return;

    command.forward = limit_linear_acceleration(command.forward);
    last_sent_ = command;

    const auto channels = processor_->process(command);
    const int channel_a_value = to_trainer_value(channels.first_output);
    const int channel_b_value = to_trainer_value(channels.second_output);

    logger_->debug("send", {{"channel_a", config_.linear_channel},
                            {"channel_b", config_.angular_channel},
                            {"channel_a_val", channel_a_value},
                            {"channel_b_val", channel_b_value}});

    write_trainer_channels(channel_a_value, channel_b_value);
}

double OpenTxTransmitter::limit_linear_acceleration(double linear_command) {
    if (max_normalized_linear_rate_per_s_ <= 0.0) return linear_command;

    const double now = clock_->now();

    if (!trainer_mixed_in(get_channel_value(config_.trainer_enable_channel))) {
        prev_linear_command_ = 0.0;
        last_send_time_ = now;
        return linear_command;
    }

    if (!last_send_time_) {
        last_send_time_ = now;
        prev_linear_command_ = linear_command;
        return linear_command;
    }

    const double dt = now - *last_send_time_;
    last_send_time_ = now;
    if (dt <= 0.0) return linear_command;

    const double max_delta = max_normalized_linear_rate_per_s_ * dt;
    const double limited = std::clamp(linear_command, prev_linear_command_ - max_delta,
                                      prev_linear_command_ + max_delta);
    if (limited != linear_command) {
        logger_->debug("accel_limited", {{"requested", linear_command},
                                         {"limited", limited},
                                         {"prev", prev_linear_command_},
                                         {"dt", dt}});
    }
    prev_linear_command_ = limited;
    return limited;
}

void OpenTxTransmitter::write_trainer_channels(int channel_a_value, int channel_b_value) {
    const bool channel_a_ok = serial_.write("trainer " + std::to_string(config_.linear_channel) +
                                            " " + std::to_string(channel_a_value) + "\r\n");
    const bool channel_b_ok = serial_.write("trainer " + std::to_string(config_.angular_channel) +
                                            " " + std::to_string(channel_b_value) + "\r\n");

    if (!channel_a_ok || !channel_b_ok) {
        logger_->warning("write_failed_reconnecting", {{"channel_a_write_ok", channel_a_ok},
                                                       {"channel_b_write_ok", channel_b_ok}});
        serial_.close();
        next_reconnect_attempt_ = std::chrono::steady_clock::now();
        return;
    }
    ++commands_sent_;
}

TransmitterLinkReport OpenTxTransmitter::link_report() const {
    TransmitterLinkReport report;
    report.links = {MonitorLink::TRANSMIT, MonitorLink::CRSF_TELEMETRY};
    report.commands_sent = commands_sent_;
    report.telemetry_frames = crsf_parser_.crc_valid_frames();
    report.last_sent = last_sent_;
    return report;
}

int OpenTxTransmitter::get_channel_value(int channel_idx) const {
    if (!latest_channels_ || channel_idx < 0 || channel_idx >= kMaxChannels) return 0;
    return std::clamp(static_cast<int>((*latest_channels_)[channel_idx]), -kOpenTxRawChannelMax,
                      kOpenTxRawChannelMax);
}

void OpenTxTransmitter::log_switch_states() {
    if (!latest_channels_) {
        logger_->info("switch_states", {{"has_switch_states", false}});
        return;
    }
    const int trainer_raw = get_channel_value(config_.trainer_enable_channel);
    const int init_raw = config_.init_button_channel
                             ? get_channel_value(static_cast<int>(*config_.init_button_channel))
                             : 0;
    const bool autonomy_enabled = trainer_mixed_in(trainer_raw);
    const bool init_pressed = init_raw > config_.init_button_threshold;
    const auto states = std::make_tuple(autonomy_enabled, init_pressed);
    if (last_logged_switch_states_ == states) return;
    last_logged_switch_states_ = states;
    logger_->info("switch_states", {{"has_switch_states", true},
                                    {"autonomy_enabled", static_cast<int>(autonomy_enabled)},
                                    {"autonomy_raw", trainer_raw},
                                    {"init_button", static_cast<int>(init_pressed)},
                                    {"init_button_raw", init_raw}});
}

bool OpenTxTransmitter::did_init_button_press() {
    if (!latest_channels_) return false;

    if (!config_.init_button_channel) return false;
    const int64_t channel_idx = *config_.init_button_channel;
    if (channel_idx < 0 || channel_idx >= kMaxChannels) return false;

    bool is_pressed = (*latest_channels_)[channel_idx] > config_.init_button_threshold;

    if (is_pressed && !init_button_was_pressed_) {
        init_button_was_pressed_ = true;
        return true;
    }
    if (!is_pressed) {
        init_button_was_pressed_ = false;
    }
    return false;
}

int OpenTxTransmitter::to_trainer_value(double normalized) {
    int value = static_cast<int>(normalized * kOpenTxTrainerOutputMax);
    return std::clamp(value, -kOpenTxTrainerOutputMax, kOpenTxTrainerOutputMax);
}

void OpenTxTransmitter::handle_packet(const CrsfLinkStatistics& pkt) {
    logger_->debug("link_statistics", {{"up_lq", pkt.up_link_quality_pct},
                                       {"up_rssi", -static_cast<int>(pkt.up_rssi_ant1_neg_dbm)},
                                       {"down_lq", pkt.down_link_quality_pct},
                                       {"down_rssi", -static_cast<int>(pkt.down_rssi_neg_dbm)}});
}

void OpenTxTransmitter::handle_packet(const CrsfBattery& pkt) {
    logger_->debug("battery", {{"voltage", pkt.voltage_v}, {"current", pkt.current_a}});
}

void OpenTxTransmitter::handle_packet(const CrsfAttitude& pkt) {
    logger_->debug("attitude",
                   {{"roll", pkt.roll_rad}, {"pitch", pkt.pitch_rad}, {"yaw", pkt.yaw_rad}});
}

void OpenTxTransmitter::handle_packet(const CrsfFlightMode& pkt) {
    logger_->debug("flight_mode", {{"mode", pkt.flight_mode}});
}

void OpenTxTransmitter::process_channel_updates(const std::vector<uint8_t>& bytes) {
    auto channel_updates = channels_parser_.process(bytes);
    if (channel_updates.empty()) return;

    latest_channels_ = channel_updates.back();
    last_channel_time_ = std::chrono::steady_clock::now();

    std::vector<int> channel_values(latest_channels_->begin(), latest_channels_->end());
    logger_->debug("channels", {{"values", channel_values}});
}

bool OpenTxTransmitter::channels_fresh() const {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - last_channel_time_)
               .count() < config_.channel_stream_stall_timeout_s;
}

TransmitterStatus OpenTxTransmitter::get_status() const {
    const bool connected = serial_.is_open();
    const bool receiving = connected && channels_fresh();
    return {
        .connected = connected,
        .receiving_channels = receiving,
        .has_trainer_autonomy_switch = true,
        .autonomy_switch_on = receiving && latest_channels_.has_value() &&
                              trainer_mixed_in(get_channel_value(config_.trainer_enable_channel))};
}

void OpenTxTransmitter::reconnect_if_needed() {
    if (serial_.reopening()) {
        if (const auto opened = serial_.take_reopen_result()) finish_opening(*opened);
        return;
    }

    const auto now = std::chrono::steady_clock::now();
    if (now < next_reconnect_attempt_) return;
    if (serial_.is_open()) {
        if (channels_fresh()) return;
        const auto stalled_ms =
            std::chrono::duration_cast<std::chrono::milliseconds>(now - last_channel_time_).count();
        logger_->warning("channels_stalled_reconnecting",
                         {{"stalled_ms", static_cast<int>(stalled_ms)}});
    }
    next_reconnect_attempt_ = now + kReconnectInterval;
    serial_.start_reopening();
}

}  // namespace auto_battlebot
