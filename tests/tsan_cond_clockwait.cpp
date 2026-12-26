#ifdef AUTO_BATTLEBOT_THREAD_SANITIZED

#include <pthread.h>

#include <chrono>
#include <ctime>

namespace {

std::chrono::nanoseconds to_duration(const timespec &time) {
    return std::chrono::seconds(time.tv_sec) + std::chrono::nanoseconds(time.tv_nsec);
}

std::chrono::nanoseconds now(clockid_t clock) {
    timespec time{};
    clock_gettime(clock, &time);
    return to_duration(time);
}

}  // namespace

extern "C" int pthread_cond_clockwait(pthread_cond_t *cond, pthread_mutex_t *mutex, clockid_t clock,
                                      const timespec *deadline) {
    const auto realtime_deadline = now(CLOCK_REALTIME) + (to_duration(*deadline) - now(clock));
    const auto seconds = std::chrono::floor<std::chrono::seconds>(realtime_deadline);
    timespec converted{};
    converted.tv_sec = static_cast<time_t>(seconds.count());
    converted.tv_nsec = static_cast<long>((realtime_deadline - seconds).count());
    return pthread_cond_timedwait(cond, mutex, &converted);
}

#endif
