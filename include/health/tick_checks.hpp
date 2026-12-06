#pragma once

#include <deque>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "health/monitor_check.hpp"
#include "health/performance_monitor_config.hpp"

namespace auto_battlebot {

struct FractionSpec {
    PerformanceCheck check;
    std::string message;
    std::function<std::optional<bool>(const MonitorTick &)> hit;
    double threshold;
    bool fire_above;
    std::map<std::string, double> extra_values;
};

std::vector<FractionSpec> fraction_specs(const PerformanceMonitorConfiguration &config);

class WindowedFractionCheck : public MonitorCheck {
   public:
    WindowedFractionCheck(FractionSpec spec, int min_ticks);

    void record(const MonitorTick &tick) override;
    void evaluate(double now, std::vector<CheckResult> &firing) const override;
    void prune(double boundary) override;

   private:
    FractionSpec spec_;
    int min_ticks_;
    std::deque<std::pair<double, bool>> window_;
};

class EspNowQualityCheck : public MonitorCheck {
   public:
    explicit EspNowQualityCheck(const PerformanceMonitorConfiguration &config);

    void record(const MonitorTick &tick) override;
    void evaluate(double now, std::vector<CheckResult> &firing) const override;
    void prune(double boundary) override;

   private:
    struct Sample {
        double t = 0.0;
        std::optional<double> ack_percent;
        std::optional<double> command_age_ms;
    };

    double min_ack_percent_;
    double max_command_age_ms_;
    int min_ticks_;
    std::deque<Sample> window_;
};

class PhantomTrackCheck : public MonitorCheck {
   public:
    explicit PhantomTrackCheck(const PerformanceMonitorConfiguration &config);

    void record(const MonitorTick &tick) override;
    void evaluate(double now, std::vector<CheckResult> &firing) const override;

   private:
    double sigma_m_;
    double still_speed_mps_;
    double min_duration_s_;
    std::map<std::string, double> still_large_since_;
    std::map<std::string, double> still_large_sigma_;
};

class YawAgreementCheck : public MonitorCheck {
   public:
    explicit YawAgreementCheck(const PerformanceMonitorConfiguration &config);

    void record(const MonitorTick &tick) override;
    void evaluate(double now, std::vector<CheckResult> &firing) const override;
    void prune(double boundary) override;

   private:
    struct YawPair {
        double t = 0.0;
        double imu = 0.0;
        double heading_rate = 0.0;
    };

    double correlation_min_;
    double min_rate_std_radps_;
    int min_pairs_;
    std::deque<YawPair> yaw_pairs_;
    std::optional<double> last_heading_t_;
    double last_heading_ = 0.0;
    double imu_sum_ = 0.0;
    int imu_count_ = 0;
};

class LatchedCheck : public MonitorCheck {
   public:
    void record(const MonitorTick &tick) override;
    void evaluate(double now, std::vector<CheckResult> &firing) const override;

   private:
    std::optional<int> guard_state_;
    std::optional<FirmwareInfo> firmware_;
    std::optional<uint16_t> host_protocol_version_;
};

}  // namespace auto_battlebot
