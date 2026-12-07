#include "health/monitor_publisher.hpp"

#include <utility>

#include "health/link_spec.hpp"

namespace auto_battlebot {

namespace {

DiagnosticLevel warning_level(WarningSeverity severity) {
    return severity == WarningSeverity::RED ? DiagnosticLevel::ERROR : DiagnosticLevel::WARN;
}

DiagnosticsData warning_data(const PerformanceWarning &warning) {
    DiagnosticsData data;
    for (const auto &[key, value] : warning.values) data[key] = value;
    data["start_s"] = warning.start_s;
    return data;
}

}  // namespace

void MonitorPublisher::publish(const PerformanceMonitor &monitor, DiagnosticsModuleLogger &logger,
                               double now) {
    std::map<PerformanceCheck, PerformanceWarning> shown;
    for (const PerformanceWarning &warning : monitor.active()) {
        DiagnosticsData data = warning_data(warning);
        data["duration_s"] = now - warning.start_s;
        logger.log(warning_level(warning.severity), check_name(warning.check), data,
                   warning.message);
        shown[warning.check] = warning;
    }

    const std::vector<PerformanceWarning> &ended = monitor.ended();
    std::map<PerformanceCheck, const PerformanceWarning *> latest_end;
    std::map<PerformanceCheck, const PerformanceWarning *> unpublished;
    for (size_t i = ended_seen_; i < ended.size(); ++i) {
        const PerformanceWarning &warning = ended[i];
        latest_end[warning.check] = &warning;
        const auto previous = shown_.find(warning.check);
        if (previous != shown_.end() && previous->second.start_s == warning.start_s) continue;
        if (shown.contains(warning.check)) continue;
        const auto worst = unpublished.find(warning.check);
        if (worst == unpublished.end() || warning.severity >= worst->second->severity) {
            unpublished[warning.check] = &warning;
        }
    }
    ended_seen_ = ended.size();

    for (const auto &[check, warning] : unpublished) {
        DiagnosticsData data = warning_data(*warning);
        data["end_s"] = warning->end_s.value_or(now);
        data["duration_s"] = warning->end_s.value_or(now) - warning->start_s;
        logger.log(warning_level(warning->severity), check_name(check), data, warning->message);
        shown[check] = *warning;
    }

    for (const auto &[check, warning] : shown_) {
        if (shown.contains(check)) continue;
        double end_s = warning.end_s.value_or(now);
        const auto found = latest_end.find(check);
        if (!warning.end_s && found != latest_end.end()) end_s = found->second->end_s.value_or(now);
        logger.info(check_name(check), {{"start_s", warning.start_s}, {"end_s", end_s}}, "cleared");
    }
    shown_ = std::move(shown);

    for (const LinkStatus &link : monitor.link_status(now)) {
        if (!link.expected) continue;
        const PerformanceCheck check = link_check(link.link);
        if (shown_.contains(check)) continue;
        DiagnosticsData data{{"total", static_cast<int>(link.total)}, {"age_s", link.age_s}};
        if (link.rate_hz) data["rate_hz"] = *link.rate_hz;
        logger.info(check_name(check), data);
    }
}

}  // namespace auto_battlebot
