#pragma once
// Temp::adcCallback's heater decision on the host (src/Temperature.hpp), in the firmware's order and with its own code:
// the crossing's tip conversion as the reading (TipReading.hpp: the count, the two-sample mean), the PID at every
// frame (Kvasir::Control::Pid in ApplicationConfig.hpp's integer units), the fixed frame of heat and reading
// (HeatFrame.hpp), the tip guard's feeds (TipGuard.hpp: conversion() and powerUpdate() every half-cycle).
// tests/tip_guard_test.cpp and tests/heater_control_test.cpp drive it with a simulated tip; no clock is read.
#include "Cartridge.hpp"
#include "HeatFrame.hpp"
#include "SecondTool.hpp"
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

    HeaterPid           pid{firmwareGains()};
    Cartridge::Selector cartridge{};
    Cartridge::Type     appliedType{Cartridge::Type::unknown};
    HeatFrame           frame{};
    TimePoint           lastPidAt{};
    Centi               lastC{};
    bool                haveC{false};
    Centi               reading{};        // Temp::lastTempVal
    SecondTool          others{};         // looks at channels 2 and 3
    std::int32_t        out{};            // the PID's last output, per mille of full power
    bool                tripped{false};   // the last call's feeds tripped (Temp::tripOff)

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
        frame.crossing();
        bool const counts = frame.clear() && !others.scanning();
        cartridge.crossing(false);   // the heater went off before the crossing
        if(counts) {
            reading = TipReading::mean(c, haveC ? lastC : c);
            lastC   = c;
            haveC   = true;
        }
        if(frame.reading()) {
            out       = pid.update(TipReading::count(setpoint),
                                   TipReading::count(reading),
                                   now - lastPidAt);
            lastPidAt = now;
            frame.begin(guard.fault() == TipFault::jumping ? 0 : out);
            frame.looking = !guard.latched()
                         && others.begin(1,
                                         out > 0,
                                         guard.fault() == TipFault::secondTool,
                                         SecondTool::heatedOf(guard));
        }
        // Temp::switchOn: refused while the transformer is hot or the guard says no
        bool heat = frame.due(positive) && cartridge.mayHeat() && !inhibited && guard.mayHeat(now);
        if(inhibited || guard.fault() != TipFault::none) { pid.reset(); }   // Temp::heatAllowed

        if(counts && guard.conversion(now, raw, c, reading, setpoint, removed)) { off(heat); }
        if(frame.looking) { static_cast<void>(others.overdue(1, frame.slot)); }
        if(frame.looking && others.take(1, frame.slot, raw, c) && guard.others(now, others.seen()))
        {
            off(heat);
        }
        if(heat) { frame.heated(positive); }
        // Er1's full power, the PID asking for it
        if(counts
           && guard.powerUpdate(now,
                                reading,
                                out > Cartridge::fullPowerAbove(cartridge.type) && !inhibited))
        {
            off(heat);
        }
        if((guard.fault() != TipFault::none || removed) && cartridge.drop()) {
            others.doubt();
            changed(guard);
        }
        if(removed) { others.doubt(); }
        return heat;
    }

    /// What an empty connector's input reads, by the mains polarity (measured 2026-12-29 with a cartridge in the heated one).
    static std::uint16_t emptyRaw(bool positive) {
        return static_cast<std::uint16_t>(positive ? 65'520 : 1'200);
    }

    /// The connector whose thermocouple the next crossing's conversion reads: 1 is the heated one.
    [[nodiscard]] std::uint8_t reads() const { return frame.looking ? others.amplifier() : 1; }

    /// Every half-cycle's peak: the look's changeovers.
    void atPeak() {
        if(frame.looking) { static_cast<void>(others.next(1, frame.slot)); }
    }

    /// A heated half-cycle's peak, after guard.currentSample(). False: the heater goes off at once.
    bool peak(Guard& guard) {
        if(guard.fault() != TipFault::none || !cartridge.peak(guard.lastHeatedCurrent())) {
            return true;
        }
        bool const named = cartridge.type != Cartridge::Type::unknown;
        if(!named) { frame.reset(); }
        changed(guard);
        return named;
    }

private:
    void changed(Guard& guard) {   // Temp::cartridgeChanged
        if(Cartridge::sameProfile(appliedType, cartridge.type)) { return; }
        appliedType = cartridge.type;
        pid.setGains(Cartridge::gainsFor(firmwareGains(), cartridge.type));
        pid.reset();
        out = 0;
        frame.reset();
        guard.cartridge(cartridge.type);
    }

    void off(bool& heat) {
        heat          = false;
        tripped       = true;
        frame.looking = false;   // Temp::endLook
        others.breakOff();
        frame.reset();
    }
};
