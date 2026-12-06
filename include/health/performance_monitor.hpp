#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "health/link_check.hpp"
#include "health/link_report.hpp"
#include "health/monitor_check.hpp"
#include "health/performance_check.hpp"
#include "health/performance_monitor_config.hpp"

namespace auto_battlebot {

struct PerformanceWarning {
    PerformanceCheck check = PerformanceCheck::CAMERA_FRAMES_LINK;
    WarningSeverity severity = WarningSeverity::WARN;
    double start_s = 0.0;
    std::optional<double> end_s;
    std::string message;
    std::map<std::string, double> values;
};

class PerformanceMonitor {
   public:
    explicit PerformanceMonitor(PerformanceMonitorConfiguration config);

    void add_link_events(MonitorLink link, double now, uint64_t count = 1);
    void set_link_total(MonitorLink link, uint64_t total);
    void set_link_source(MonitorLink link, std::function<uint64_t()> source);
    bool has_link_source(MonitorLink link) const;
    void set_link_expected(MonitorLink link, bool expected, double now);

    void record_tick(const MonitorTick &tick);
    void evaluate(double now);

    std::vector<PerformanceWarning> active() const;
    const std::vector<PerformanceWarning> &ended() const { return ended_; }
    std::vector<LinkStatus> link_status(double now) const;
    const PerformanceMonitorConfiguration &config() const { return config_; }

   private:
    LinkTracker &tracker(MonitorLink link);
    const LinkTracker &tracker(MonitorLink link) const;
    void apply(double now, const std::vector<CheckResult> &firing);

    PerformanceMonitorConfiguration config_;
    std::vector<std::unique_ptr<MonitorCheck>> checks_;
    std::array<LinkCheck *, kMonitorLinkCount> links_{};
    std::map<PerformanceCheck, PerformanceWarning> active_;
    std::vector<PerformanceWarning> ended_;
};

}  // namespace auto_battlebot
