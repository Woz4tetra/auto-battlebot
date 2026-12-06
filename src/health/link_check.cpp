#include "health/link_check.hpp"

#include <spdlog/fmt/fmt.h>

#include <algorithm>

namespace auto_battlebot {

LinkTracker::LinkTracker(MonitorLink link, double window_s) : link_(link), window_s_(window_s) {}

void LinkTracker::add_events(double now, uint64_t count) {
    last_event_s_.store(now, std::memory_order_relaxed);
    has_event_.store(true, std::memory_order_relaxed);
    pushed_.fetch_add(count, std::memory_order_release);
}

void LinkTracker::set_total(uint64_t total) { pushed_.store(total, std::memory_order_relaxed); }

void LinkTracker::set_source(std::function<uint64_t()> source) { source_ = std::move(source); }

void LinkTracker::set_expected(bool expected, double now) {
    if (expected == expected_) return;
    expected_ = expected;
    if (!expected) return;
    update(now);
    expected_since_ = now;
    last_change_s_.reset();
    samples_.clear();
    samples_.emplace_back(now, total_);
}

void LinkTracker::update(double now) {
    const uint64_t total = source_ ? source_() : pushed_.load(std::memory_order_acquire);
    if (total == total_) return;
    total_ = total;
    last_change_s_ = now;
    if (expected_) samples_.emplace_back(now, total);
}

void LinkTracker::prune(double boundary) {
    while (samples_.size() > 1 && samples_[1].first <= boundary) samples_.pop_front();
}

std::optional<double> LinkTracker::rate(double now) const {
    if (!expected_ || now - expected_since_ < window_s_) return std::nullopt;
    const double boundary = now - window_s_;
    uint64_t baseline = samples_.empty() ? total_ : samples_.front().second;
    for (const auto &[t, total] : samples_) {
        if (t > boundary) break;
        baseline = total;
    }
    return static_cast<double>(total_ - baseline) / window_s_;
}

double LinkTracker::age(double now) const {
    double since = last_change_s_.value_or(expected_since_);
    if (!source_ && has_event_.load(std::memory_order_relaxed)) {
        since = std::max(expected_since_, last_event_s_.load(std::memory_order_relaxed));
    }
    return std::max(0.0, now - since);
}

LinkStatus LinkTracker::status(double now) const {
    return {link_, expected_, total_, rate(now), expected_ ? age(now) : 0.0};
}

LinkCheck::LinkCheck(const LinkSpec &spec, LinkLimits limits, double grace_s, double window_s)
    : check_(spec.check), limits_(limits), grace_s_(grace_s), tracker_(spec.link, window_s) {}

void LinkCheck::evaluate(double now, std::vector<CheckResult> &firing) const {
    if (!tracker_.expected() || now - tracker_.expected_since() < grace_s_) return;
    const double age = tracker_.age(now);
    const std::string name = link_name(tracker_.link());
    if (age > limits_.max_age_s) {
        firing.push_back({check_,
                          WarningSeverity::RED,
                          fmt::format("{} silent for {:.2f} s", name, age),
                          {{"age_s", age}, {"max_age_s", limits_.max_age_s}}});
        return;
    }
    const auto rate = tracker_.rate(now);
    if (rate && *rate > 0.0 && *rate < limits_.min_rate_hz) {
        firing.push_back(
            {check_,
             WarningSeverity::WARN,
             fmt::format("{} at {:.1f} Hz, below {:.1f} Hz", name, *rate, limits_.min_rate_hz),
             {{"rate_hz", *rate}, {"min_rate_hz", limits_.min_rate_hz}}});
    }
}

}  // namespace auto_battlebot
