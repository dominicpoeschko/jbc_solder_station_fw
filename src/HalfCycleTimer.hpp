#pragma once
// TC4 as the half-cycle timer, the heater's timing: the zero-cross event that starts the tip conversion also restarts
// it (EVSYS channel 1), compare 0 interrupts at the half-cycle's peak (Temp starts the current conversion there) and
// compare 1 a little before the next crossing (Temp switches the heater off). Until 2026-11-06 the main loop polled
// both against ZCD's predictions and was up to a loop turn late - 740 us, more than the 600 us the switch-off has
// before the crossing (notes/bench.md "The main loop's cost").
//
// SAM D21 (DS40001882L, TC chapter 30; errata DS80000760):
// - COUNT16, NFRQ: the counter runs up to its MAX (30.8.1 MODE, WAVEGEN); GCLK0 (48 MHz) / PRESCALER DIV16 = 3 MHz,
//   so 16 bits last 21.8 ms - longer than a 50 Hz (10 ms) or 60 Hz (8.3 ms) half-cycle. PRESCSYNC RESYNC: a retrigger
//   resets the prescaler too (30.8.1), the compares count from the event itself.
// - EVACT RETRIGGER with TCEI (30.8.7): the event clears and restarts the counter; "enabling the counter will not
//   start the counter. The counter will start on the next incoming event" (30.6.2.5.2 l.26471).
// - ONESHOT (CTRLBSET, 30.6.3.1 l.26701): it stops at its overflow and the next retrigger event restarts it - no
//   compare comes without a crossing 21.8 ms before.
// - Asynchronous event path only: "The TC requires only asynchronous event inputs" (30.6.4.3), errata 1.17.2 (no
//   SYNC/RESYNC channel for a TC). The compares are taken as interrupts, not events: errata 1.17.1 (spurious TC
//   match and overflow events).
// - EVSYS user 0x13 is TC4 (Table 24-2 l.18306; the vendor SVD called it TC1 - chip_atsamd21 chip.svd, renamed
//   2026-11-06); GCLK channel 0x1C is TC4/TC5 (Table 15-3 l.5230, HW::ClockSettings::peripheryClockInit); the APB
//   gate APBCMASK.TC4 (PM::Enable).
// - A write to CCx while the last write still synchronizes stalls the bus until it is done (14.3.1.1 l.4335); the
//   delay is 5-6 GCLK_TC + 2-3 APB periods (14.3.1.8): ~0.2 us on the 48 MHz GCLK0, so the two CC writes per
//   crossing cost nothing worth a wait.
#include "AdcTiming.hpp"
#include "HWConfig.hpp"

#include <algorithm>
#include <atomic>
#include <chip/atsam_common/SamWaitBounds.hpp>
#include <chrono>
#include <cstdint>
#include <ratio>

template<typename Evsys>
struct HalfCycleTimer {
    using Tc = Kvasir::Peripheral::TC_COUNT16::Registers<4>;

    static constexpr std::int64_t tickHz = HW::clockSpeedValue / 16;
    using Ticks = std::chrono::duration<std::int64_t, std::ratio<1, tickHz>>;
    static constexpr std::int64_t maxTicks{0xFFFF};
    static_assert(Ticks{maxTicks} > std::chrono::milliseconds{12},
                  "a 60 Hz or 50 Hz half-cycle must end before the 16 bits do");

    /// The registers, then the event channel and the interrupt; from Temp's first turn, before the ADC is set up.
    /// `half` and `offBefore`: the first schedule() (ZCD's 10 ms until it has measured).
    template<typename Half,
             typename OffBefore>
    static void init(Half      half,
                     OffBefore offBefore) {
        apply(Kvasir::PM::Enable<Tc::baseAddr>::action{});
        apply(set(Tc::CTRLA::swrst));
        synced();
        // the enable-protected configuration while it is off (30.8.1, 30.8.7), each in its own apply(): one list
        // goes out highest address first, not as written
        apply(Tc::CTRLA::overrideDefaults(write(Tc::CTRLA::MODEValC::count16),
                                          write(Tc::CTRLA::WAVEGENValC::nfrq),
                                          write(Tc::CTRLA::PRESCALERValC::div16),
                                          write(Tc::CTRLA::PRESCSYNCValC::resync)));
        apply(Tc::EVCTRL::overrideDefaults(write(Tc::EVCTRL::EVACTValC::retrigger),
                                           set(Tc::EVCTRL::tcei)));
        apply(set(Tc::CTRLBSET::oneshot));
        synced();
        schedule(half, offBefore);
        apply(set(Tc::INTFLAG::mc0), set(Tc::INTFLAG::mc1));   // write-one-to-clear
        apply(set(Tc::INTENSET::mc0), set(Tc::INTENSET::mc1));
        apply(set(Tc::CTRLA::enable));
        synced();
        apply(Evsys::template setupEventChannel<Evsys::Channel::ch1,
                                                Evsys::Generator::eic_extint12,
                                                Evsys::User::tc4,
                                                Evsys::Path::asynchronous,
                                                Evsys::Edge::no_evt_output>());
        apply(makeEnable(Kvasir::Interrupt::tc4));
    }

    /// The half-cycle that started at the last crossing, `half` long: compare 0 at its peak, compare 1 `offBefore`
    /// ahead of its end. Written while it runs - from the tip conversion's interrupt, tens of microseconds in, far
    /// below both compares.
    template<typename Half,
             typename OffBefore>
    static void schedule(Half      half,
                         OffBefore offBefore) {
        // 48 MHz ticks to 3 MHz ones: a division by 16, shifts (no __udivmoddi4)
        auto const h    = std::chrono::duration_cast<Ticks>(half).count();
        auto const b    = std::chrono::duration_cast<Ticks>(offBefore).count();
        auto const peak = std::clamp<std::int64_t>(h / 2, 1, maxTicks);
        auto const off  = std::clamp<std::int64_t>(h - b, peak + 1, maxTicks);
        apply(write(Tc::CC<0>::cc, static_cast<std::uint16_t>(peak)));
        apply(write(Tc::CC<1>::cc, static_cast<std::uint16_t>(off)));
        peak_.store(static_cast<std::uint16_t>(peak), std::memory_order_relaxed);
        off_.store(static_cast<std::uint16_t>(off), std::memory_order_relaxed);
        half_.store(static_cast<std::uint16_t>(std::clamp<std::int64_t>(h, off + 1, maxTicks)),
                    std::memory_order_relaxed);
    }

    /// Is the next `length` clear of the mains-synchronous interrupts: the crossing's (the zero-cross, the tip
    /// conversion's), this timer's two compares (and the current conversion compare 0 starts), the next crossing?
    /// For main-loop work an interrupt must not stretch (a 1-Wire slot). From the time since the last crossing
    /// (count()) against the compares as scheduled; always clear while the timer is stopped (no crossing within its
    /// 21.8 ms: nothing is coming). Each event is closed from `length` + guard before it to the end of its interrupts
    /// after it: the crossing and compare 0 for one ADC result (AdcTiming::conversion, 427 us since 2026-11-07) plus
    /// its interrupt and a margin, the switch-off a few us. The margins are the ones measured with the 27 us
    /// conversion before (sanitize, 2026-11-07: tip conversion + interrupt ~60 us after the edge, current ~50 us after
    /// compare 0) less that conversion; the 427 us is computed, not measured yet (run_sheet.md).
    template<typename Length>
    static bool quietFor(Length length) {
        if(get<0>(apply(read(Tc::STATUS::stop)))) { return true; }
        auto const t = static_cast<std::int32_t>(count());
        auto const reach
          = t + static_cast<std::int32_t>(std::chrono::duration_cast<Ticks>(length).count())
          + guard;
        auto const clearOf = [&](std::int32_t event, std::int32_t after) {
            return reach < event || t > event + after;
        };
        return t > afterCrossing && clearOf(peak_.load(std::memory_order_relaxed), afterPeak)
            && clearOf(off_.load(std::memory_order_relaxed), afterOff)
            && reach < half_.load(std::memory_order_relaxed);
    }

    /// Compare 0 as last scheduled: the peak, in ticks after the crossing.
    static std::uint16_t peak() { return peak_.load(std::memory_order_relaxed); }

    /// The interrupt: `atPeak()` for compare 0, `beforeCrossing()` for compare 1; the flags are cleared either way.
    template<typename AtPeak,
             typename BeforeCrossing>
    static void onIsr(AtPeak&&         atPeak,
                      BeforeCrossing&& beforeCrossing) {
        auto const flags = apply(read(Tc::INTFLAG::mc0, Tc::INTFLAG::mc1));
        if(get<0>(flags)) {
            apply(set(Tc::INTFLAG::mc0));
            atPeak();
        }
        if(get<1>(flags)) {
            apply(set(Tc::INTFLAG::mc1));
            beforeCrossing();
        }
    }

    /// The counter now, through a read request (READREQ.RREQ with ADDR = COUNT's offset 0x10, 30.8.2): ticks since
    /// the last crossing's event.
    static std::uint16_t count() {
        apply(Tc::READREQ::overrideDefaults(
          write(Tc::READREQ::addr, Kvasir::Register::value<std::uint16_t, 0x10>()),
          set(Tc::READREQ::rreq)));
        synced();
        return static_cast<std::uint16_t>(get<0>(apply(read(Tc::COUNT::count))));
    }

private:
    template<typename Rep,
             typename Period>
    static constexpr std::int32_t ticksOf(std::chrono::duration<Rep,
                                                                Period> d) {
        return static_cast<std::int32_t>(std::chrono::duration_cast<Ticks>(d).count());
    }

    static constexpr std::int32_t guard = ticksOf(std::chrono::microseconds{10});
    /// The tip result and its interrupt (the PID's update with it: the longest).
    static constexpr std::int32_t afterCrossing
      = ticksOf(AdcTiming::conversion + std::chrono::microseconds{120});
    /// The current result and its interrupt.
    static constexpr std::int32_t afterPeak
      = ticksOf(AdcTiming::conversion + std::chrono::microseconds{75});
    static constexpr std::int32_t afterOff = ticksOf(std::chrono::microseconds{30});
    static_assert(
      ticksOf(std::chrono::milliseconds{4}) > afterPeak + afterCrossing,
      "the windows leave room between them in a 60 Hz half-cycle (8.3 ms, its peak at 4.2 ms)");

    // the schedule as last written (the zero-cross interrupt), for quietFor() in the main loop
    static inline std::atomic<std::uint16_t> peak_{};
    static inline std::atomic<std::uint16_t> off_{};
    static inline std::atomic<std::uint16_t> half_{};

    static void synced() {
        static_cast<void>(Kvasir::Register::waitUntil<Kvasir::Chip::Sam::SyncBound>(
          Kvasir::Register::isClear(Tc::STATUS::syncbusy)));
    }
};
