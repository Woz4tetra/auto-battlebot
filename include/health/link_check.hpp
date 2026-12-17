#pragma once

#include <atomic>
#include <cstdint>
#include <deque>
#include <functional>
#include <optional>
#include <utility>
#include <vector>

#include "health/link_spec.hpp"
#include "health/monitor_check.hpp"

namespace auto_battlebot {

struct LinkStatus {
    MonitorLink link = MonitorLink::CAMERA_FRAMES;
    bool expected = false;
    uint64_t total = 0;
    std::optional<double> rate_hz;
    double age_s = 0.0;
};

class LinkTracker {
   public:
    LinkTracker(MonitorLink link, double window_s);

    void add_events(double now, uint64_t count = 1);
    void set_total(uint64_t total);
    void set_source(std::function<uint64_t()> source);
    bool has_source() const { return static_cast<bool>(source_); }
    void set_expected(bool expected, double now);

    void update(double now);
    void prune(double boundary);

    MonitorLink link() const { return link_; }
    bool expected() const { return expected_; }
    double expected_since() const { return expected_since_; }
    std::optional<double> rate(double now) const;
    double age(double now) const;
    LinkStatus status(double now) const;

   private:
    MonitorLink link_;
    double window_s_;
    std::atomic<uint64_t> pushed_{0};
    std::atomic<double> last_event_s_{0.0};
    std::atomic<bool> has_event_{false};
    std::function<uint64_t()> source_;
    bool expected_ = false;
    double expected_since_ = 0.0;
    uint64_t total_ = 0;
    std::optional<double> last_change_s_;
    std::deque<std::pair<double, uint64_t>> samples_;
};

class LinkCheck : public MonitorCheck {
   public:
    LinkCheck(const LinkSpec &spec, LinkLimits limits, double grace_s, double window_s);

    LinkTracker &tracker() { return tracker_; }
    const LinkTracker &tracker() const { return tracker_; }

    void evaluate(double now, std::vector<CheckResult> &firing) const override;
    void prune(double boundary) override { tracker_.prune(boundary); }

   private:
    PerformanceCheck check_;
    LinkLimits limits_;
    double grace_s_;
    LinkTracker tracker_;
};

}  // namespace auto_battlebot
