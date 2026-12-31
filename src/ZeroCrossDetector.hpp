//
// Created by patrick on 1/5/22.
//
#pragma once

#include "HWConfig.hpp"
#include "kvasir/Io/Io.hpp"

#include <atomic>
#include <chip/atsam_common/EIC.hpp>
#include <chrono>

/// The mains zero crossings on an EXTINT line (both edges, no pull, no filter, with its event
/// output for the heater timing). Listing it in Startup is all it takes; EicPriority is the
/// NVIC priority of the EIC interrupt (all lines on it must agree).
template<typename Clock, typename ZCpin, int EicPriority>
struct ZeroCrossDectecor {
    static constexpr std::size_t averages = 64;

    /// How long the half-cycle that began at the last crossing will last: the average of the edges of its kind
    /// (Temp schedules its half-cycle timer with it).
    static inline std::atomic<typename Clock::duration> nextHalf{std::chrono::milliseconds{10}};

    /// The half-wave since the last crossing: the pin's level after it, the same one in every run.
    static inline bool                       edge{false};
    static inline typename Clock::duration   avgE1{std::chrono::milliseconds{10}};
    static inline typename Clock::duration   avgE2{std::chrono::milliseconds{10}};
    static inline std::size_t                currentAverages{};
    static inline typename Clock::time_point lastCrossing{};

    /// Called from this interrupt at every crossing, after the averages: the half-cycle that just ended, as measured,
    /// and the one that starts, as expected (Temp schedules its half-cycle timer here - the ADC's tip conversion can
    /// come before this interrupt, it has the higher priority).
    using CrossingHook = void (*)(typename Clock::duration ended,
                                  typename Clock::duration next);
    static inline CrossingHook onCrossing{nullptr};

    /// How long ago the hardware edge was when this interrupt runs (Temp: its half-cycle timer's count - the edge's
    /// event restarts it): a crossing's time is the edge's, however late this interrupt runs behind a higher priority
    /// one or masked interrupts. nullptr (before the timer runs): this interrupt's own time.
    using EdgeAge = typename Clock::duration (*)();
    static inline EdgeAge edgeAge{nullptr};
    /// The last crossing's edgeAge: how late this interrupt ran (the loop report).
    static inline typename Clock::duration lastEdgeAge{};

    static void edgeCallback() {
        auto       now = Clock::now();
        auto const age = edgeAge != nullptr ? edgeAge() : typename Clock::duration{};
        now -= age;
        lastEdgeAge = age;
        // the level, not a toggle: a toggle's half-wave depended on the moment of the boot, and tweezers heat each arm
        // in its own (2026-12-29)
        edge = apply(read(ZCpin{}));
        if(edge) {
            if(currentAverages != averages) { ++currentAverages; }
        }

        auto&       currentAvg = edge ? avgE1 : avgE2;
        auto const& nextAvg    = edge ? avgE2 : avgE1;
        auto const  ended      = now - lastCrossing;

        // warming up, the running mean (its runtime divisor is a 64-bit division: ~30 us at 48 MHz, measured
        // 2026-11-06 - it delayed everything after it in this interrupt past the ADC's); then a moving average
        // with a weight of 1/8, a shift
        if(currentAverages < averages) {
            currentAvg = (currentAvg * currentAverages + ended * 8) / (currentAverages + 8);
        } else {
            currentAvg += (ended - currentAvg) / 8;
        }

        nextHalf.store(nextAvg, std::memory_order_relaxed);
        lastCrossing = now;
        if(onCrossing != nullptr) { onCrossing(ended, nextAvg); }
    }

    using EicLine = Kvasir::EIC::ExtInt<ZCpin,
                                        Kvasir::EIC::InterruptType::edgeBoth,
                                        &edgeCallback,
                                        EicPriority,
                                        Kvasir::Io::PullConfiguration::pullNone,
                                        false,
                                        true>;

    using Provides                                = typename EicLine::Provides;
    using Claims                                  = typename EicLine::Claims;
    using SubIsrs                                 = typename EicLine::SubIsrs;
    static constexpr auto initStepPinConfig       = EicLine::initStepPinConfig;
    static constexpr auto initStepPeripheryConfig = EicLine::initStepPeripheryConfig;
};
