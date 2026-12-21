#pragma once

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "diagnostics_logger/diagnostics_module_logger.hpp"
#include "health/child_output_stream.hpp"
#include "health/config.hpp"

namespace auto_battlebot {

std::optional<std::string> parse_nvpmodel_mode(const std::string& output);

class HealthLogger {
   public:
    explicit HealthLogger(const HealthConfiguration& config);
    void maybe_log();
    void record_tick(double tick_ms);

    std::optional<double> soc_temperature_c() const { return soc_temperature_c_; }
    const std::string& get_last_compute_mode() const { return last_compute_mode_; }

   private:
    HealthConfiguration config_;
    std::shared_ptr<DiagnosticsModuleLogger> logger_;
    std::chrono::steady_clock::time_point last_sample_time_;
    bool has_sampled_ = false;
    std::unique_ptr<ChildOutputStream> tegrastats_;
    bool tegrastats_unavailable_ = false;
    bool compute_mode_initialized_ = false;

    std::optional<double> soc_temperature_c_;
    std::string last_compute_mode_;

    std::chrono::steady_clock::time_point heartbeat_window_start_;
    bool heartbeat_window_started_ = false;
    uint64_t heartbeat_ticks_ = 0;
    double max_tick_ms_ = 0.0;

    bool power_hwmon_scanned_ = false;
    std::string vdd_in_voltage_path_;
    std::string vdd_in_current_path_;
    std::string soctherm_oc_dir_;
    long long last_oc_event_counts_[3] = {0, 0, 0};
    bool has_last_oc_event_counts_ = false;

    void perform_sampling();
    void emit_heartbeat_if_due(std::chrono::steady_clock::time_point now);

    static bool is_x86();
    static bool command_exists(const std::string& command);
    static std::string trim(const std::string& value);
    static std::vector<std::string> split(const std::string& input, char delimiter);
    static bool run_command(const std::string& command, std::string& output);
    static bool parse_double(const std::string& value, double& out);
    static bool parse_int(const std::string& value, int& out);

    static bool read_sysfs_line(const std::string& path, std::string& out);

    bool start_tegrastats_stream();
    void stop_tegrastats_stream();
    bool collect_tegrastats();
    void scan_power_hwmon();
    bool collect_jetson_power();
    void collect_compute_mode();
    bool collect_x86_health();
    bool collect_nvidia_smi();
    bool collect_cpu_temp_sysfs_or_sensors();
    bool collect_disk_usage();
};

}  // namespace auto_battlebot
