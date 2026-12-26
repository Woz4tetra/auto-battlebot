#pragma once

#include <espnow_protocol.h>

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>

#include "auto_battlebot/msg/link/link.pb.h"
#include "auto_battlebot/msg/telemetry.pb.h"
#include "diagnostics_logger/diagnostics_module_logger.hpp"
#include "mcap_recorder/mcap_recorder.hpp"
#include "publisher/output_channel.hpp"
#include "serial/background_serial_port.hpp"
#include "transmitter/config.hpp"
#include "transmitter/drive_processor_interface.hpp"
#include "transmitter/transmitter_interface.hpp"
#include "viz/viz_sink.hpp"

namespace auto_battlebot {

class EspNowTransmitter : public TransmitterInterface {
   public:
    using PortOpener = std::function<std::shared_ptr<SerialPort>(const std::string &path)>;

    static std::shared_ptr<SerialPort> open_dongle(const std::string &path);

    EspNowTransmitter(const EspNowTransmitterConfiguration &config, std::shared_ptr<VizSink> sink,
                      std::shared_ptr<McapRecorder> mcap_recorder,
                      PortOpener open_port = open_dongle);

    bool initialize() override;
    CommandFeedback update() override;
    TransmitterStatus get_status() const override;
    TransmitterLinkReport link_report() const override;
    void send(StickCommand command) override;
    bool did_init_button_press() override { return false; }
    void enable() override { enabled_ = true; }
    void disable() override;

   private:
    static void on_frame(void *context, uint8_t type, const uint8_t *payload, uint8_t length);
    void handle_frame(uint8_t type, const uint8_t *payload, uint8_t length);
    void handle_telemetry(const msg::link::Telemetry &telemetry);
    void handle_firmware_info(const espnow_protocol::FirmwareInfoPayload &info);
    void log_health();
    bool robot_ignored_commands_for(double seconds) const;
    void reconnect_if_needed();
    void schedule_next_reconnect();
    bool finish_opening(bool opened);
    bool write_command(const msg::link::Command &command);
    double limit_linear_acceleration(double linear_command);

    EspNowTransmitterConfiguration config_;
    std::shared_ptr<DiagnosticsModuleLogger> logger_;
    std::unique_ptr<DriveProcessorInterface> processor_;
    OutputChannel telemetry_channel_;

    BackgroundSerialPort dongle_;
    espnow_protocol::SerialFrameParser parser_;
    uint32_t seq_ = 0;
    bool enabled_ = false;
    double max_normalized_linear_rate_per_s_ = 0.0;
    double prev_linear_command_ = 0.0;
    std::optional<std::chrono::steady_clock::time_point> last_send_time_;
    std::chrono::steady_clock::time_point next_reconnect_attempt_ =
        std::chrono::steady_clock::now();

    std::optional<msg::link::LinkStats> link_stats_;
    std::chrono::steady_clock::time_point last_dongle_frame_time_{};
    std::optional<msg::link::LinkStats> link_stats_at_last_log_;
    uint64_t retired_robot_frames_since_health_log_ = 0;
    uint64_t retired_dongle_frames_since_health_log_ = 0;
    uint64_t undecodable_frames_ = 0;
    uint64_t telemetry_frames_ = 0;
    uint64_t imu_samples_ = 0;
    uint64_t commands_sent_ = 0;
    std::optional<double> ack_percent_;
    std::optional<StickCommand> last_sent_;
    std::optional<FirmwareInfo> firmware_;
    uint64_t telemetry_frames_at_last_log_ = 0;
    uint64_t commands_sent_at_last_log_ = 0;
    bool sent_in_last_health_period_ = false;
    std::optional<int64_t> min_round_trip_us_since_health_log_;
    std::chrono::steady_clock::time_point last_health_log_{};

    std::optional<msg::link::Telemetry> latest_telemetry_;
    msg::RobotTelemetry recorded_telemetry_;
    std::chrono::steady_clock::time_point latest_telemetry_time_{};
};

constexpr std::chrono::milliseconds kTelemetryStale{100};

DriveProcessorInterface::Channels espnow_telemetry_channels(const msg::link::Telemetry &telemetry);

uint32_t espnow_monotonic_us();

int64_t espnow_round_trip_us(uint32_t now_us, uint32_t jetson_tx_us);

FirmwareInfo decode_firmware_info(const espnow_protocol::FirmwareInfoPayload &info);

std::optional<double> espnow_yaw_rate_ccw_radps(const msg::link::Telemetry &telemetry);

}  // namespace auto_battlebot
