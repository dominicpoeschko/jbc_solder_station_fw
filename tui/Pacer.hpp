#pragma once
// How often jbc_tui draws (uc_log's printer/FramePacer.hpp, the same rules): the link thread asks for a frame with
// every report, as often as the station sends them (a Status for every change of the heater flag: up to one a mains
// half-cycle, 100 a second, while the delivery interleaves the heat); the screen draws at most once per interval. A
// request while a frame is scheduled is the same frame; one during a frame (after begin()) is the next one, so nothing
// asked for is lost. Input is not paced - a key or a click is drawn at once - and drewFor() makes such a frame count.
//
// The decision is a function of the time it is handed, never of a clock it reads: tests/tui_model_test.cpp gives the
// time points.
//
//   link thread:  if(pacer.request()) post_delayed(wake, pacer.delay(now));   // the first request since begin()
//   UI thread:    wake: if(auto d = pacer.delay(now); d > 0) post_delayed(wake, d); else { pacer.begin(now); frame(); }
#include <algorithm>
#include <atomic>
#include <chrono>
#include <limits>

namespace Tui {

class Pacer {
public:
    using Clock     = std::chrono::steady_clock;
    using Duration  = Clock::duration;
    using TimePoint = Clock::time_point;

    /// 33 ms: 30 frames a second.
    static constexpr Duration defaultInterval = std::chrono::milliseconds{33};

    explicit Pacer(Duration interval = defaultInterval) : interval_{interval} {}

    /// A frame is wanted. From any thread. True: the caller posts the wake-up (nothing is scheduled yet).
    bool request() { return !scheduled_.exchange(true, std::memory_order_acq_rel); }

    /// How long to wait before the frame (zero: draw now).
    [[nodiscard]] Duration delay(TimePoint now) const {
        auto const last = last_.load(std::memory_order_acquire);
        if(last == never) { return Duration::zero(); }
        auto const due = TimePoint{Duration{last}} + interval_;
        return now >= due ? Duration::zero() : due - now;
    }

    /// UI thread, as a frame starts (before it takes what it shows): a request from now on is a new frame.
    void begin(TimePoint now) {
        last_.store(now.time_since_epoch().count(), std::memory_order_release);
        scheduled_.store(false, std::memory_order_release);
    }

    /// UI thread: a frame drawn for input; the next paced one waits an interval from it.
    void drewFor(TimePoint now) {
        last_.store(now.time_since_epoch().count(), std::memory_order_release);
    }

    [[nodiscard]] Duration interval() const { return interval_; }

    void setInterval(Duration interval) { interval_ = std::max(interval, Duration::zero()); }

private:
    static constexpr Duration::rep never = std::numeric_limits<Duration::rep>::min();

    Duration                   interval_;
    std::atomic<bool>          scheduled_{false};
    std::atomic<Duration::rep> last_{never};   // the last frame's start (since the epoch)
};

}   // namespace Tui
