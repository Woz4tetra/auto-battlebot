#pragma once

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <thread>

#include "diagnostics_logger/diagnostics_module_logger.hpp"
#include "health/config.hpp"
#include "health/health_sampler.hpp"
#include "thread_safety/mutex.hpp"

namespace auto_battlebot {

class HealthLogger {
   public:
    using SampleSource = std::function<HealthSample()>;

    explicit HealthLogger(const HealthConfiguration& config);
    HealthLogger(const HealthConfiguration& config, SampleSource collect_sample);
    ~HealthLogger();

    HealthLogger(const HealthLogger&) = delete;
    HealthLogger& operator=(const HealthLogger&) = delete;

    void maybe_log();
    void record_tick(double tick_ms);

    std::optional<double> soc_temperature_c() const { return soc_temperature_c_; }
    const std::string& get_last_compute_mode() const { return last_compute_mode_; }

   private:
    HealthConfiguration config_;
    SampleSource collect_sample_;
    std::shared_ptr<DiagnosticsModuleLogger> logger_;

    std::optional<double> soc_temperature_c_;
    std::string last_compute_mode_;

    std::chrono::steady_clock::time_point heartbeat_window_start_;
    bool heartbeat_window_started_ = false;
    uint64_t heartbeat_ticks_ = 0;
    double max_tick_ms_ = 0.0;

    Mutex mutex_;
    std::condition_variable stop_cv_;
    std::optional<HealthSample> finished_sample_ GUARDED_BY(mutex_);
    bool stop_ GUARDED_BY(mutex_) = false;
    std::thread sampling_thread_;

    bool acquire_logger();
    void sample_until_stopped();
    std::optional<HealthSample> take_finished_sample();
    void log_sample(const HealthSample& sample);
    void emit_heartbeat_if_due(std::chrono::steady_clock::time_point now);
};

}  // namespace auto_battlebot
