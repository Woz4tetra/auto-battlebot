#include "health/health_logger.hpp"

#include <algorithm>
#include <utility>

#include "diagnostics_logger/diagnostics_logger.hpp"
#include "spdlog/spdlog.h"

namespace auto_battlebot {

HealthLogger::HealthLogger(const HealthConfiguration& config)
    : HealthLogger(config, [sampler = std::make_shared<HealthSampler>(config)] {
          return sampler->sample();
      }) {}

HealthLogger::HealthLogger(const HealthConfiguration& config, SampleSource collect_sample)
    : config_(config), collect_sample_(std::move(collect_sample)) {}

HealthLogger::~HealthLogger() {
    {
        MutexLock lock(mutex_);
        stop_ = true;
    }
    stop_cv_.notify_all();
    if (sampling_thread_.joinable()) sampling_thread_.join();
}

void HealthLogger::maybe_log() {
    if (config_.enable && acquire_logger()) {
        if (!sampling_thread_.joinable()) {
            sampling_thread_ = std::thread(&HealthLogger::sample_until_stopped, this);
        }
        if (const auto sample = take_finished_sample()) log_sample(*sample);
    }
    emit_heartbeat_if_due(std::chrono::steady_clock::now());
}

void HealthLogger::record_tick(double tick_ms) {
    heartbeat_ticks_++;
    max_tick_ms_ = std::max(max_tick_ms_, tick_ms);
}

bool HealthLogger::acquire_logger() {
    if (!logger_ && DiagnosticsLogger::is_initialized()) {
        logger_ = DiagnosticsLogger::get_logger("health");
    }
    return logger_ != nullptr;
}

void HealthLogger::sample_until_stopped() {
    while (true) {
        HealthSample sample = collect_sample_();
        MutexLock lock(mutex_);
        if (stop_) return;
        finished_sample_ = std::move(sample);
        lock.wait_for(stop_cv_, std::chrono::milliseconds(config_.sample_period_ms));
        if (stop_) return;
    }
}

std::optional<HealthSample> HealthLogger::take_finished_sample() {
    MutexLock lock(mutex_);
    return std::exchange(finished_sample_, std::nullopt);
}

void HealthLogger::log_sample(const HealthSample& sample) {
    if (sample.soc_temperature_c) soc_temperature_c_ = sample.soc_temperature_c;
    if (sample.compute_mode) last_compute_mode_ = *sample.compute_mode;
    for (const HealthSection& section : sample.sections) {
        logger_->log(section.level, section.name, section.data, section.message);
    }
}

void HealthLogger::emit_heartbeat_if_due(std::chrono::steady_clock::time_point now) {
    if (!heartbeat_window_started_) {
        heartbeat_window_start_ = now;
        heartbeat_window_started_ = true;
        return;
    }
    const auto elapsed_ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(now - heartbeat_window_start_)
            .count();
    if (elapsed_ms < 1000) {
        return;
    }
    spdlog::debug("runner heartbeat: ticks={} tick_ms_max={:.2f}", heartbeat_ticks_, max_tick_ms_);
    heartbeat_window_start_ = now;
    heartbeat_ticks_ = 0;
    max_tick_ms_ = 0.0;
}

}  // namespace auto_battlebot
