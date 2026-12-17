#include "health/tick_checks.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <utility>

namespace auto_battlebot {
namespace {

double wrap_angle(double angle) { return std::remainder(angle, 2.0 * std::numbers::pi); }

std::optional<double> pearson(const std::vector<double> &a, const std::vector<double> &b) {
    const size_t n = a.size();
    if (n < 2) return std::nullopt;
    double mean_a = 0.0;
    double mean_b = 0.0;
    for (size_t i = 0; i < n; ++i) {
        mean_a += a[i];
        mean_b += b[i];
    }
    mean_a /= static_cast<double>(n);
    mean_b /= static_cast<double>(n);
    double cov = 0.0;
    double var_a = 0.0;
    double var_b = 0.0;
    for (size_t i = 0; i < n; ++i) {
        cov += (a[i] - mean_a) * (b[i] - mean_b);
        var_a += (a[i] - mean_a) * (a[i] - mean_a);
        var_b += (b[i] - mean_b) * (b[i] - mean_b);
    }
    if (var_a <= 0.0 || var_b <= 0.0) return std::nullopt;
    return cov / std::sqrt(var_a * var_b);
}

double standard_deviation(const std::vector<double> &values) {
    if (values.size() < 2) return 0.0;
    double mean = 0.0;
    for (double v : values) mean += v;
    mean /= static_cast<double>(values.size());
    double var = 0.0;
    for (double v : values) var += (v - mean) * (v - mean);
    return std::sqrt(var / static_cast<double>(values.size()));
}

struct Fraction {
    int hits = 0;
    int total = 0;
    double value() const { return total > 0 ? static_cast<double>(hits) / total : 0.0; }
};

template <typename Sample>
void prune_before(std::deque<Sample> &window, double boundary) {
    while (!window.empty() && window.front().t < boundary) window.pop_front();
}

}  // namespace

std::vector<FractionSpec> fraction_specs(const PerformanceMonitorConfiguration &config) {
    const double slew_difference = config.slew_difference;
    const double guard_scale_floor = config.guard_scale_floor;
    std::vector<FractionSpec> specs;
    specs.push_back({PerformanceCheck::SLEW_BINDING,
                     "sent command differs from the policy command",
                     [slew_difference](const MonitorTick &tick) -> std::optional<bool> {
                         if (!tick.policy_linear || !tick.sent_linear) return std::nullopt;
                         return std::abs(*tick.policy_linear - *tick.sent_linear) > slew_difference;
                     },
                     config.slew_tick_fraction,
                     true,
                     {{"difference", slew_difference}}});
    specs.push_back({PerformanceCheck::GUARD_BINDING,
                     "motor guard is scaling commands",
                     [guard_scale_floor](const MonitorTick &tick) -> std::optional<bool> {
                         if (!tick.guard_scale) return std::nullopt;
                         return *tick.guard_scale < guard_scale_floor;
                     },
                     config.guard_tick_fraction,
                     true,
                     {{"scale_floor", guard_scale_floor}}});
    specs.push_back({PerformanceCheck::CALIBRATION,
                     "our robot is outside the field box",
                     [](const MonitorTick &tick) -> std::optional<bool> {
                         if (!tick.field || !tick.our_pose) return std::nullopt;
                         return std::abs(tick.our_pose->x) > 0.5 * tick.field->x ||
                                std::abs(tick.our_pose->y) > 0.5 * tick.field->y;
                     },
                     config.calibration_outside_fraction,
                     true,
                     {}});
    specs.push_back(
        {PerformanceCheck::OUR_TRACKING,
         "our robot track coverage is low",
         [](const MonitorTick &tick) -> std::optional<bool> { return tick.our_pose.has_value(); },
         config.tracking_coverage_min,
         false,
         {}});
    specs.push_back({PerformanceCheck::OPPONENT_TRACKING,
                     "opponent track coverage is low",
                     [](const MonitorTick &tick) -> std::optional<bool> {
                         if (!tick.opponent_expected) return std::nullopt;
                         return tick.opponent_present;
                     },
                     config.tracking_coverage_min,
                     false,
                     {}});
    return specs;
}

WindowedFractionCheck::WindowedFractionCheck(FractionSpec spec, int min_ticks)
    : spec_(std::move(spec)), min_ticks_(min_ticks) {}

void WindowedFractionCheck::record(const MonitorTick &tick) {
    if (!tick.autonomy_driving) return;
    const std::optional<bool> hit = spec_.hit(tick);
    if (hit) window_.emplace_back(tick.t, *hit);
}

void WindowedFractionCheck::prune(double boundary) {
    while (!window_.empty() && window_.front().first < boundary) window_.pop_front();
}

void WindowedFractionCheck::evaluate(double, std::vector<CheckResult> &firing) const {
    Fraction fraction;
    for (const auto &[t, hit] : window_) {
        ++fraction.total;
        fraction.hits += hit ? 1 : 0;
    }
    if (fraction.total < min_ticks_) return;
    const double value = fraction.value();
    const bool fires = spec_.fire_above ? value > spec_.threshold : value < spec_.threshold;
    if (!fires) return;
    std::map<std::string, double> values = spec_.extra_values;
    if (spec_.fire_above) {
        values["fraction"] = value;
        values["max_fraction"] = spec_.threshold;
    } else {
        values["coverage"] = value;
        values["min_coverage"] = spec_.threshold;
    }
    firing.push_back({spec_.check, WarningSeverity::WARN, spec_.message, std::move(values)});
}

EspNowQualityCheck::EspNowQualityCheck(const PerformanceMonitorConfiguration &config)
    : min_ack_percent_(config.espnow_min_ack_percent),
      max_command_age_ms_(config.espnow_max_command_age_ms),
      min_ticks_(config.min_window_ticks) {}

void EspNowQualityCheck::record(const MonitorTick &tick) {
    if (!tick.autonomy_driving) return;
    window_.push_back({tick.t, tick.espnow_ack_percent, tick.command_age_ms});
}

void EspNowQualityCheck::prune(double boundary) { prune_before(window_, boundary); }

void EspNowQualityCheck::evaluate(double, std::vector<CheckResult> &firing) const {
    Fraction ack_low;
    Fraction age_high;
    double min_ack = 100.0;
    double max_age = 0.0;
    for (const Sample &sample : window_) {
        if (sample.ack_percent) {
            ++ack_low.total;
            min_ack = std::min(min_ack, *sample.ack_percent);
            ack_low.hits += *sample.ack_percent < min_ack_percent_ ? 1 : 0;
        }
        if (sample.command_age_ms) {
            ++age_high.total;
            max_age = std::max(max_age, *sample.command_age_ms);
            age_high.hits += *sample.command_age_ms > max_command_age_ms_ ? 1 : 0;
        }
    }
    if (ack_low.total >= min_ticks_ && ack_low.hits > 0) {
        firing.push_back({PerformanceCheck::ESPNOW_LINK,
                          WarningSeverity::WARN,
                          "ESP-NOW ack rate is low",
                          {{"ack_percent", min_ack}, {"min_ack_percent", min_ack_percent_}}});
    } else if (age_high.total >= min_ticks_ && age_high.hits > 0) {
        firing.push_back(
            {PerformanceCheck::ESPNOW_LINK,
             WarningSeverity::WARN,
             "ESP-NOW command age is high",
             {{"command_age_ms", max_age}, {"max_command_age_ms", max_command_age_ms_}}});
    }
}

PhantomTrackCheck::PhantomTrackCheck(const PerformanceMonitorConfiguration &config)
    : sigma_m_(config.phantom_sigma_m),
      still_speed_mps_(config.phantom_still_speed_mps),
      min_duration_s_(config.phantom_min_duration_s) {}

void PhantomTrackCheck::record(const MonitorTick &tick) {
    std::map<std::string, double> still_since;
    std::map<std::string, double> still_sigma;
    for (const MonitorTrack &track : tick.tracks) {
        if (track.sigma_m <= sigma_m_ || track.speed_mps >= still_speed_mps_) continue;
        const auto previous = still_large_since_.find(track.name);
        still_since[track.name] = previous != still_large_since_.end() ? previous->second : tick.t;
        still_sigma[track.name] = track.sigma_m;
    }
    still_large_since_ = std::move(still_since);
    still_large_sigma_ = std::move(still_sigma);
}

void PhantomTrackCheck::evaluate(double now, std::vector<CheckResult> &firing) const {
    for (const auto &[name, since] : still_large_since_) {
        const double still_s = now - since;
        if (still_s < min_duration_s_) continue;
        firing.push_back({PerformanceCheck::PHANTOM_TRACK,
                          WarningSeverity::WARN,
                          name + " is reported with a large sigma and not moving",
                          {{"sigma_m", still_large_sigma_.at(name)},
                           {"still_s", still_s},
                           {"max_sigma_m", sigma_m_}}});
        return;
    }
}

YawAgreementCheck::YawAgreementCheck(const PerformanceMonitorConfiguration &config)
    : correlation_min_(config.yaw_correlation_min),
      min_rate_std_radps_(config.yaw_min_rate_std_radps),
      min_pairs_(config.yaw_min_pairs) {}

void YawAgreementCheck::record(const MonitorTick &tick) {
    if (tick.imu_yaw_rate_ccw_radps) {
        imu_sum_ += *tick.imu_yaw_rate_ccw_radps;
        ++imu_count_;
    }
    if (tick.our_pose && tick.our_heading_measured) {
        if (last_heading_t_ && tick.t > *last_heading_t_ && imu_count_ > 0) {
            const double rate =
                wrap_angle(tick.our_pose->yaw - last_heading_) / (tick.t - *last_heading_t_);
            yaw_pairs_.push_back({tick.t, imu_sum_ / imu_count_, rate});
        }
        last_heading_t_ = tick.t;
        last_heading_ = tick.our_pose->yaw;
        imu_sum_ = 0.0;
        imu_count_ = 0;
    } else if (!tick.our_pose) {
        last_heading_t_.reset();
    }
}

void YawAgreementCheck::prune(double boundary) { prune_before(yaw_pairs_, boundary); }

void YawAgreementCheck::evaluate(double, std::vector<CheckResult> &firing) const {
    if (static_cast<int>(yaw_pairs_.size()) < min_pairs_) return;
    std::vector<double> imu;
    std::vector<double> heading;
    for (const YawPair &pair : yaw_pairs_) {
        imu.push_back(pair.imu);
        heading.push_back(pair.heading_rate);
    }
    if (standard_deviation(imu) < min_rate_std_radps_) return;
    const double value = pearson(imu, heading).value_or(0.0);
    if (value >= correlation_min_) return;
    firing.push_back({PerformanceCheck::YAW_RATE_DISAGREEMENT,
                      WarningSeverity::WARN,
                      "IMU yaw rate disagrees with the tracked heading",
                      {{"correlation", value},
                       {"min_correlation", correlation_min_},
                       {"pairs", static_cast<double>(imu.size())}}});
}

void LatchedCheck::record(const MonitorTick &tick) {
    if (tick.guard_state) guard_state_ = tick.guard_state;
    if (tick.firmware) firmware_ = tick.firmware;
    if (tick.host_protocol_version) host_protocol_version_ = tick.host_protocol_version;
}

void LatchedCheck::evaluate(double, std::vector<CheckResult> &firing) const {
    if (guard_state_ && *guard_state_ == kGuardStateTripped) {
        firing.push_back({PerformanceCheck::THERMAL_TRIP,
                          WarningSeverity::RED,
                          "firmware thermal trip latched",
                          {{"guard_state", static_cast<double>(*guard_state_)}}});
    }
    if (firmware_ && host_protocol_version_ &&
        firmware_->protocol_version != *host_protocol_version_) {
        firing.push_back(
            {PerformanceCheck::FIRMWARE_PROTOCOL,
             WarningSeverity::RED,
             "firmware protocol " + std::to_string(firmware_->protocol_version) + " (build " +
                 firmware_->build + "), host speaks " + std::to_string(*host_protocol_version_),
             {{"firmware_protocol_version", static_cast<double>(firmware_->protocol_version)},
              {"host_protocol_version", static_cast<double>(*host_protocol_version_)}}});
    }
}

}  // namespace auto_battlebot
