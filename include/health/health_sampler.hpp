#pragma once

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "diagnostics_logger/diagnostics_backend_interface.hpp"
#include "diagnostics_logger/diagnostics_utils.hpp"
#include "health/child_output_stream.hpp"
#include "health/config.hpp"

namespace auto_battlebot {

std::optional<std::string> parse_nvpmodel_mode(const std::string& output);

struct HealthSection {
    DiagnosticLevel level = DiagnosticLevel::OK;
    std::string name;
    DiagnosticsData data;
    std::string message;
};

struct HealthSample {
    std::vector<HealthSection> sections;
    std::optional<double> soc_temperature_c;
    std::optional<std::string> compute_mode;

    void debug(const std::string& section, const DiagnosticsData& data,
               const std::string& message = "");
    void warning(const std::string& section, const DiagnosticsData& data,
                 const std::string& message = "");
};

class HealthSampler {
   public:
    explicit HealthSampler(const HealthConfiguration& config);
    HealthSample sample();

   private:
    HealthConfiguration config_;
    HealthSample sample_;
    std::unique_ptr<ChildOutputStream> tegrastats_;
    bool tegrastats_unavailable_ = false;
    bool compute_mode_initialized_ = false;

    bool power_hwmon_scanned_ = false;
    std::string vdd_in_voltage_path_;
    std::string vdd_in_current_path_;
    std::string soctherm_oc_dir_;
    long long last_oc_event_counts_[3] = {0, 0, 0};
    bool has_last_oc_event_counts_ = false;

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
