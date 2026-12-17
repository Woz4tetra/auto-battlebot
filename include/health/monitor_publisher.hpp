#pragma once

#include <cstddef>
#include <map>

#include "diagnostics_logger/diagnostics_module_logger.hpp"
#include "health/performance_monitor.hpp"

namespace auto_battlebot {

class MonitorPublisher {
   public:
    void publish(const PerformanceMonitor &monitor, DiagnosticsModuleLogger &logger, double now);

   private:
    size_t ended_seen_ = 0;
    std::map<PerformanceCheck, PerformanceWarning> shown_;
};

}  // namespace auto_battlebot
