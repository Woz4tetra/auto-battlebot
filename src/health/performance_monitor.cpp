#include "health/performance_monitor.hpp"

#include <utility>

#include "health/tick_checks.hpp"

namespace auto_battlebot {

PerformanceMonitor::PerformanceMonitor(PerformanceMonitorConfiguration config)
    : config_(std::move(config)) {
    for (const LinkSpec &spec : kLinkSpecs) {
        auto check = std::make_unique<LinkCheck>(spec, config_.link(spec.link),
                                                 config_.link_grace_s, config_.window_s);
        links_[static_cast<size_t>(spec.link)] = check.get();
        checks_.push_back(std::move(check));
    }
    for (FractionSpec &spec : fraction_specs(config_)) {
        checks_.push_back(
            std::make_unique<WindowedFractionCheck>(std::move(spec), config_.min_window_ticks));
    }
    checks_.push_back(std::make_unique<EspNowQualityCheck>(config_));
    checks_.push_back(std::make_unique<PhantomTrackCheck>(config_));
    checks_.push_back(std::make_unique<YawAgreementCheck>(config_));
    checks_.push_back(std::make_unique<LatchedCheck>());
}

LinkTracker &PerformanceMonitor::tracker(MonitorLink link) {
    return links_[static_cast<size_t>(link)]->tracker();
}

const LinkTracker &PerformanceMonitor::tracker(MonitorLink link) const {
    return links_[static_cast<size_t>(link)]->tracker();
}

void PerformanceMonitor::add_link_events(MonitorLink link, double now, uint64_t count) {
    tracker(link).add_events(now, count);
}

void PerformanceMonitor::set_link_total(MonitorLink link, uint64_t total) {
    tracker(link).set_total(total);
}

void PerformanceMonitor::set_link_source(MonitorLink link, std::function<uint64_t()> source) {
    tracker(link).set_source(std::move(source));
}

bool PerformanceMonitor::has_link_source(MonitorLink link) const {
    return tracker(link).has_source();
}

void PerformanceMonitor::set_link_expected(MonitorLink link, bool expected, double now) {
    tracker(link).set_expected(expected, now);
}

void PerformanceMonitor::record_tick(const MonitorTick &tick) {
    for (const auto &check : checks_) check->record(tick);
}

void PerformanceMonitor::apply(double now, const std::vector<CheckResult> &firing) {
    std::map<PerformanceCheck, const CheckResult *> by_check;
    for (const CheckResult &result : firing) {
        const auto existing = by_check.find(result.check);
        if (existing == by_check.end() || result.severity > existing->second->severity) {
            by_check[result.check] = &result;
        }
    }
    for (auto it = active_.begin(); it != active_.end();) {
        const auto firing_now = by_check.find(it->first);
        if (firing_now == by_check.end() || firing_now->second->severity != it->second.severity) {
            it->second.end_s = now;
            ended_.push_back(it->second);
            it = active_.erase(it);
        } else {
            ++it;
        }
    }
    for (const auto &[check, result] : by_check) {
        auto [it, inserted] = active_.try_emplace(check);
        PerformanceWarning &warning = it->second;
        if (inserted) {
            warning.check = check;
            warning.start_s = now;
        }
        warning.severity = result->severity;
        warning.message = result->message;
        warning.values = result->values;
    }
}

void PerformanceMonitor::evaluate(double now) {
    for (LinkCheck *link : links_) link->tracker().update(now);
    const double boundary = now - config_.window_s;
    for (const auto &check : checks_) check->prune(boundary);
    std::vector<CheckResult> firing;
    for (const auto &check : checks_) check->evaluate(now, firing);
    apply(now, firing);
}

std::vector<PerformanceWarning> PerformanceMonitor::active() const {
    std::vector<PerformanceWarning> out;
    out.reserve(active_.size());
    for (const auto &[check, warning] : active_) out.push_back(warning);
    return out;
}

std::vector<LinkStatus> PerformanceMonitor::link_status(double now) const {
    std::vector<LinkStatus> out;
    out.reserve(links_.size());
    for (const LinkCheck *link : links_) out.push_back(link->tracker().status(now));
    return out;
}

}  // namespace auto_battlebot
