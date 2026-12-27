#pragma once
// Temp::adcCallback's heater decision on the host (src/Temperature.hpp), in the firmware's order and with its own code:
// the crossing's tip conversion as the reading (TipReading.hpp: the count, the two-sample mean), the PID at every
// half-cycle (Kvasir::Control::Pid in ApplicationConfig.hpp's integer units), the polarity-steered delivery
// (TipReading::Delivery), the tip guard's feeds (TipGuard.hpp: conversion() and powerUpdate() every half-cycle).
// tests/tip_guard_test.cpp and tests/heater_control_test.cpp drive it with a simulated tip; no clock is read.
#include "TipGuard.hpp"
#include "TipReading.hpp"
#include "remote/Tunables.hpp"

#include <chrono>
#include <cstdint>
#include <kvasir/Control/Pid.hpp>
#include <ratio>

/// ApplicationConfig.hpp HeaterPid: 0.01 °C in, per mille of full power out, gains in thousandths, tau and dt in ms.
using HeaterPid = Kvasir::Control::Pid<std::int32_t, std::milli, std::chrono::milliseconds>;

/// The firmware's gains: the tunables' defaults, which remote/Remote.hpp's static_asserts pin to heaterGains.
inline HeaterPid::Gains firmwareGains() {
    auto const v = Remote::defaults();
    return HeaterPid::Gains{.kp  = Remote::raw(v.kp),
                            .ki  = Remote::raw(v.ki),
                            .kd  = Remote::raw(v.kd),
                            .tau = static_cast<std::int32_t>(
                              std::chrono::duration_cast<std::chrono::milliseconds>(v.tau).count()),
                            .outMin = 0,
                            .outMax = 1000};
}

template<typename TimePoint>
struct HeaterLoop {
    using Guard = TipGuard<TimePoint>;
    using Centi = TipReading::Centi;

    HeaterPid            pid{firmwareGains()};
    TipReading::Delivery delivery{};
    TimePoint            lastPidAt{};
    Centi                lastC{};
    bool                 haveC{false};
    Centi                reading{};        // Temp::lastTempVal
    std::int32_t         out{};            // the PID's last output, per mille of full power
    bool                 tripped{false};   // the last call's feeds tripped (Temp::tripOff)

    /// The crossing's tip conversion `raw` for the half-cycle of polarity `positive`: heat it? `inhibited`: the
    /// transformer limit; `removed`: the handle's remove signal.
    bool tipConversion(Guard&        guard,
                       TimePoint     now,
                       std::uint16_t raw,
                       Centi         setpoint,
                       bool          positive,
                       bool          inhibited,
                       bool          removed) {
        tripped      = false;
        auto const c = TipReading::temperature(raw, TipReading::defaultCalibration);
        reading      = TipReading::mean(c, haveC ? lastC : c);
        lastC        = c;
        haveC        = true;

        out = pid.update(TipReading::count(setpoint), TipReading::count(reading), now - lastPidAt);
        lastPidAt = now;
        // Temp::switchOn: refused while the transformer is hot or the guard says no
        bool heat = delivery.due(out, positive) && !inhibited && guard.mayHeat(now);
        if(inhibited || guard.fault() != TipFault::none) { pid.reset(); }   // Temp::heatAllowed

        if(guard.conversion(now, raw, c, reading, setpoint, heat, removed)) { off(heat); }
        if(heat) { delivery.heated(positive); }
        // Temp::fullPowerAbove: Er1's full power, the PID asking for it
        if(guard.powerUpdate(now, reading, out > 920 && !inhibited)) { off(heat); }
        return heat;
    }

private:
    void off(bool& heat) {
        heat    = false;
        tripped = true;
        delivery.reset();
    }
};
