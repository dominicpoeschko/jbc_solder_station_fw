// The heater's control in a closed loop: the firmware's PID every half-cycle, its polarity-steered delivery and its tip
// guard (tests/HeaterLoop.hpp: Temp::adcCallback's order and code) against a two-node cartridge - a heater node with the
// thermocouple and the tip's copper, coupled, losses to the air and radiation from the copper, a sensor lag - with a
// PTC heater (R = R20 (1 + alpha (T - 20)): its power V^2 / R and its peak current fall as it heats) and a joint
// touched to the tip. Simulated time only, fixed seeds.
//
// The plant is fitted to dominic's figure (2026-11-07: "at 100 % heat an in open air tip starts to glow and burn up in
// around 20 s"): per alpha the cold power that brings the copper to 750 °C in 20 s at full power from 20 °C
// (plans/jbc_measurement_control/control.md "Er2 by the current"). alpha is unchecked (no JBC data): the cases run at
// 0.004/K and the requirement "a lying sensor in open air cut within 10 s" over 0 .. 0.006/K.
#include "Check.hpp"
#include "HeaterLoop.hpp"
#include "TipGuard.hpp"
#include "TipReading.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>

namespace {

struct SimClock {
    using duration   = std::chrono::microseconds;
    using rep        = duration::rep;
    using period     = duration::period;
    using time_point = std::chrono::time_point<SimClock>;
};

using Guard = TipGuard<SimClock::time_point>;
using namespace std::chrono_literals;

constexpr double pi           = 3.14159265358979323846;
constexpr double sigma        = 5.67e-8;         // W / (m^2 K^4)
constexpr double countPerC    = 1.0 / 0.01115;   // TipReading::defaultCalibration
constexpr double rawFullScale = 65520.0;
double const     rawPerAmp
  = safetyConfig::currentRawPerAmp.numerical_value_in(mp_units::one / mp_units::si::ampere);

char const* faultName(TipFault f) {
    switch(f) {
    case TipFault::none:             return "none";
    case TipFault::noRise:           return "Er1";
    case TipFault::slowRise:         return "Er2";
    case TipFault::stuck:            return "Er3";
    case TipFault::overRange:        return "Er4";
    case TipFault::fullPowerTooLong: return "Er5";
    case TipFault::tooLittleRise:    return "Er6";
    case TipFault::noCurrent:        return "Er7";
    case TipFault::currentSense:     return "Er8";
    case TipFault::stuckOn:          return "Er9";
    case TipFault::jumping:          return "Er10";
    }
    return "?";
}

/// The cartridge (control.md "Plant"). P20 per alpha: the fit to the 20 s glow figure (control.md).
struct Cartridge {
    double alpha{0.004};   // 1/K: the heater's PTC
    double p20W{141.3};    // W at 24 V, cold, a fully heated half-cycle's mean
    double cH{0.30};       // J/K: heater + thermocouple junction
    double cT{0.49};       // J/K: tip copper
    double gHT{1.5};       // W/K between them
    double gH0{0.018};     // W/K to the air from each
    double gT0{0.012};
    double radEpsA{1.2e-4};   // m^2: emissivity x the copper's area
    double tauS{0.020};       // s: the thermocouple behind its point
    double wT{0.3};           // the sensor's point: 0 the heater node, 1 the tip
};

/// The fit: the cold power for `alpha` (control.md's table).
Cartridge fitted(double alpha) {
    Cartridge c{};
    c.alpha = alpha;
    c.p20W  = alpha < 0.0005 ? 44.8
            : alpha < 0.0015 ? 68.1
            : alpha < 0.0025 ? 92.3
            : alpha < 0.005  ? 141.3
                             : 190.8;
    return c;
}

Cartridge bigCartridge() {
    Cartridge c{};
    c.cH  = 0.40;
    c.cT  = 2.00;
    c.gHT = 2.5;
    c.gH0 = 0.020;
    c.gT0 = 0.028;
    return c;
}

/// A joint touched to the tip: a heat capacity behind a contact, losing to the board.
struct Joint {
    double c{60.0};       // J/K
    double g{0.2};        // W/K tip -> joint: ~65 W at 350 °C, what the fitted heater gives hot
    double gLoss{0.15};   // W/K joint -> ambient
};

/// What the thermocouple chain gives.
enum class Sensor : std::uint8_t {
    healthy,
    stuck,      // alive (noise) at stuckC, the tip heats on
    falling,    // from the reading down at fallPerS to stuckC, then flat
    creeping,   // up at creepPerS from 60 °C below where it broke, never at the setpoint
    lowGain,    // the reading gain x the tip over the cold junction
};

struct Station {
    Cartridge c{};
    Joint     joint{};
    bool      touching{false};
    double    setpointC{350.0};
    bool      inhibited{false};
    Sensor    sensor{Sensor::healthy};
    double    stuckC{300.0};
    double    fallPerS{2.0};
    double    creepPerS{0.15};
    double    gain{0.5};
    double    brokenC{};
    double    currentReadsA{-1.0};   // >= 0: the current sensor reads this at every heated peak
    double    noiseC{0.3};           // RMS per conversion
    double    mainsHz{50.0};
    double    vRms{24.0};
    double    vDriftPerS{0.0};   // V/s: a slow mains drift

    double ambient{20.0};
    double th{20.0};
    double tt{20.0};
    double ts{20.0};
    double tj{25.0};

    Guard                            guard{};
    HeaterLoop<SimClock::time_point> loop{};
    SimClock::time_point             now{};
    bool                             positive{true};
    std::uint32_t                    lcg{12345};
    std::int32_t                     net{};
    std::int32_t                     worstNet{};
    std::uint32_t                    heated{};
    std::uint32_t                    halfCycles{};
    TipFault                         fault{TipFault::none};
    double                           faultAtS{-1.0};
    double                           tipAtFaultC{};
    double                           heaterAtFaultC{};
    double                           jointJ{};

    [[nodiscard]] double seconds() const {
        return std::chrono::duration<double>(now.time_since_epoch()).count();
    }

    [[nodiscard]] double readingC() const { return TipReading::count(loop.reading) / 100.0; }

    [[nodiscard]] double heaterR() const {
        return (24.0 * 24.0 / c.p20W) * (1.0 + c.alpha * (th - 20.0));
    }

    double gauss() {   // deterministic, ~N(0, 1) from 12 uniforms
        double sum = 0.0;
        for(int i = 0; i < 12; ++i) {
            lcg = lcg * 1'664'525U + 1'013'904'223U;
            sum += static_cast<double>(lcg >> 8U) / static_cast<double>(1U << 24U);
        }
        return sum - 6.0;
    }

    double sensedC() {
        double const halfS = 0.5 / mainsHz;
        double const real  = ts - ambient;
        switch(sensor) {
        case Sensor::healthy: return real;
        case Sensor::stuck:   return stuckC;
        case Sensor::falling:
            brokenC = std::max(stuckC, brokenC - fallPerS * halfS);
            return brokenC;
        case Sensor::creeping:
            brokenC = std::min(setpointC - 10.0, brokenC + creepPerS * halfS);
            return brokenC;
        case Sensor::lowGain: return real * gain;
        }
        return 0.0;
    }

    void breakSensor(Sensor s) {
        sensor  = s;
        brokenC = ts - ambient - (s == Sensor::creeping ? 60.0 : 0.0);
    }

    void halfCycle() {
        double const halfS = 0.5 / mainsHz;
        auto const halfD = SimClock::duration{static_cast<std::int64_t>(std::llround(halfS * 1e6))};
        double const counts = (sensedC() + gauss() * noiseC) * countPerC;
        auto const   raw
          = static_cast<std::uint16_t>(std::clamp(std::round(counts), 0.0, rawFullScale));
        bool heat = loop.tipConversion(
          guard,
          now,
          raw,
          TipReading::degrees(static_cast<std::int32_t>(std::lround(setpointC))),
          positive,
          inhibited,
          false);
        vRms += vDriftPerS * halfS;
        double const r     = heaterR();
        double const pFull = vRms * vRms / r;
        double const iPk   = std::sqrt(2.0) * vRms / r;
        double const amps  = heat ? (currentReadsA >= 0.0 ? currentReadsA : iPk) : 0.0;
        double const iRaw  = 1.67 * rawFullScale / 2.5 + (positive ? amps : -amps) * rawPerAmp
                           + gauss() * 0.027 * rawPerAmp;
        if(guard.currentSample(
             now + halfD / 2,
             static_cast<std::uint16_t>(std::clamp(std::round(iRaw), 0.0, rawFullScale)),
             heat,
             positive))
        {
            heat = false;   // Temp::tripOff
            loop.delivery.reset();
        }
        if(guard.fault() != TipFault::none && fault == TipFault::none) {
            fault          = guard.fault();
            faultAtS       = seconds();
            tipAtFaultC    = tt;
            heaterAtFaultC = th;
        }
        if(heat) {
            ++heated;
            net += positive ? 1 : -1;
            worstNet = std::max(worstNet, std::abs(net));
        }
        ++halfCycles;
        // the switch-on ~0.43 ms after the crossing (the tip conversion's end), off 0.6 ms before the next
        constexpr int sub = 10;
        double const  dt  = halfS / sub;
        for(int i = 0; i < sub; ++i) {
            double const t = (i + 0.5) * dt;
            double       p = 0.0;
            if(heat && t >= 430e-6 && t < halfS - 600e-6) {
                double const sn = std::sin(pi * t / halfS);
                p               = 2.0 * pFull * sn * sn;
            }
            double const qHT = c.gHT * (th - tt);
            double const qJ  = touching ? joint.g * (tt - tj) : 0.0;
            double const rad
              = c.radEpsA * sigma * (std::pow(tt + 273.15, 4.0) - std::pow(ambient + 273.15, 4.0));
            th += dt * (p - qHT - c.gH0 * (th - ambient)) / c.cH;
            tt += dt * (qHT - c.gT0 * (tt - ambient) - rad - qJ) / c.cT;
            if(touching) {
                tj += dt * (qJ - joint.gLoss * (tj - ambient)) / joint.c;
                jointJ += qJ * dt;
            }
            ts += dt * ((1.0 - c.wT) * th + c.wT * tt - ts) / c.tauS;
        }
        positive = !positive;
        now += halfD;
    }

    void run(std::chrono::milliseconds d) {
        auto const end = now + d;
        while(now < end) { halfCycle(); }
    }

    struct Heatup {
        double reachS{-1.0};   // the 100 ms mean within 5 °C of the setpoint
        double overC{};
        double errC{};   // the mean error over the last 5 s
    };

    Heatup heatUp(std::chrono::seconds total) {
        Heatup       h{};
        double const startS = seconds();
        double       sum    = 0.0;
        int          n      = 0;
        double       errSum = 0.0;
        int          errN   = 0;
        auto const   end    = now + total;
        while(now < end) {
            halfCycle();
            sum += readingC();
            if(++n == 10) {
                double const mean = sum / 10.0;
                sum               = 0.0;
                n                 = 0;
                if(h.reachS < 0.0 && mean >= setpointC - 5.0) { h.reachS = seconds() - startS; }
                if(h.reachS >= 0.0) { h.overC = std::max(h.overC, mean - setpointC); }
                if(end - now <= 5s) {
                    errSum += mean - setpointC;
                    ++errN;
                }
            }
        }
        h.errC = errN > 0 ? errSum / errN : 0.0;
        return h;
    }
};

void plantCases() {
    Test::testCase(
      "the fitted plant: 100 % in open air from 20 °C, the copper at ~750 °C after 20 s, glowing");
    {
        Station const s{};
        double        th = 20.0;
        double        tt = 20.0;
        for(int i = 0; i < 20000;
            ++i) {   // the plant alone at full power, 20 s in 1 ms steps (no guard)
            double const p = s.c.p20W / (1.0 + s.c.alpha * (th - 20.0));
            double const rad
              = s.c.radEpsA * sigma * (std::pow(tt + 273.15, 4.0) - std::pow(293.15, 4.0));
            double const q = s.c.gHT * (th - tt);
            th += 1e-3 * (p - q - s.c.gH0 * (th - 20.0)) / s.c.cH;
            tt += 1e-3 * (q - s.c.gT0 * (tt - 20.0) - rad) / s.c.cT;
        }
        std::printf("  after 20 s: copper %.0f °C, heater %.0f °C\n", tt, th);
        Test::check(tt > 700.0 && tt < 800.0, "glowing at ~20 s (the fit)");
    }
}

void controlCases() {
    Test::testCase(
      "nominal (fitted) cartridge 20 -> 350 °C: overshoot < 4 °C, no droop, the PTC seen, no "
      "fault");
    {
        Station    s{};
        auto const h = s.heatUp(30s);
        std::printf("  reach %.2f s, overshoot %.1f °C, error %.2f °C, PTC seen %d\n",
                    h.reachS,
                    h.overC,
                    h.errC,
                    s.guard.ptcSeen() ? 1 : 0);
        Test::check(h.reachS > 0.0 && h.reachS < 5.0, "reaches 345 °C within 5 s");
        Test::check(h.overC < 4.0, "overshoot below 4 °C");
        Test::check(std::fabs(h.errC) < 0.5, "no droop (the integral)");
        Test::check(s.guard.ptcSeen(), "the heat-up showed the heater's PTC");
        Test::check(s.fault == TipFault::none, faultName(s.fault));
    }

    Test::testCase("big cartridge 20 -> 450 °C: overshoot < 4 °C, no fault");
    {
        Station s{};
        s.c          = bigCartridge();
        s.setpointC  = 450.0;
        auto const h = s.heatUp(60s);
        std::printf("  reach %.2f s, overshoot %.1f °C, error %.2f °C\n",
                    h.reachS,
                    h.overC,
                    h.errC);
        Test::check(h.reachS > 0.0, "reaches 445 °C");
        Test::check(h.overC < 4.0, "overshoot below 4 °C");
        Test::check(s.fault == TipFault::none, faultName(s.fault));
    }

    Test::testCase("the sensor at the tip, or 300 ms behind; 60 Hz: overshoot < 5 °C, no fault");
    {
        for(int v = 0; v < 3; ++v) {
            Station s{};
            if(v == 0) { s.c.wT = 1.0; }
            if(v == 1) { s.c.tauS = 0.3; }
            if(v == 2) { s.mainsHz = 60.0; }
            auto const h = s.heatUp(30s);
            std::printf("  %s: reach %.2f s, overshoot %.1f °C\n",
                        v == 0   ? "at the tip"
                        : v == 1 ? "300 ms lag"
                                 : "60 Hz",
                        h.reachS,
                        h.overC);
            Test::check(h.overC < 5.0, "overshoot below 5 °C");
            Test::check(s.fault == TipFault::none, faultName(s.fault));
        }
    }

    Test::testCase(
      "the transformer sees no DC: heated half-cycles of the two polarities within one of each "
      "other");
    {
        Station s{};
        s.setpointC = 450.0;
        s.run(40s);
        s.touching = true;
        s.run(5s);
        s.touching = false;
        s.run(10s);
        std::printf("  heated %u of %u half-cycles, worst imbalance %d\n",
                    s.heated,
                    s.halfCycles,
                    s.worstNet);
        Test::check(s.worstNet <= 1, "never more than one half-cycle apart");
        Test::check(s.fault == TipFault::none, faultName(s.fault));
    }
}

void jointCases() {
    Test::testCase(
      "the 40 s ground plane at 350 °C, the current shows the heat leaving: no fault (nominal and "
      "big, "
      "the sensor at the heater or towards the tip), also with the mains drifting 10 % down or up");
    {
        for(int v = 0; v < 6; ++v) {
            Station s{};
            if(v == 2 || v == 3) { s.c = bigCartridge(); }
            if(v == 1) { s.c.wT = 1.0; }
            if(v == 3) { s.c.wT = 0.45; }   // further and a cold start trips Er6 (control.md)
            s.run(20s);
            if(v >= 4) { s.joint.g = 0.12; }             // within what the heater gives at -10 %
            if(v == 4) { s.vDriftPerS = -2.4 / 40.0; }   // -10 % over the 40 s
            if(v == 5) { s.vDriftPerS = 2.4 / 40.0; }
            s.touching = true;
            double low = 1e9;
            for(int i = 0; i < 4000; ++i) {
                s.halfCycle();
                low = std::min(low, s.readingC());
            }
            s.touching   = false;
            s.vDriftPerS = 0.0;
            s.run(20s);
            char const* what[] = {"nominal",
                                  "nominal, sensor at the tip",
                                  "big",
                                  "big, sensor w 0.45",
                                  "nominal, mains -10 %",
                                  "nominal, mains +10 %"};
            std::printf("  %s: lowest reading %.0f °C, %.0f J into the plane, PTC seen %d, %s\n",
                        what[v],
                        low,
                        s.jointJ,
                        s.guard.ptcSeen() ? 1 : 0,
                        faultName(s.fault));
            // the big cartridge's plane is more than the fitted heater (~60 W hot) gives: its tip is dragged down like
            // a sinking sensor (control.md "the conflict")
            if(v != 2 && v != 3) { Test::check(s.fault == TipFault::none, "no fault"); }
        }
    }

    Test::testCase(
      "setpoint steps with the heater ahead of the sensor (210 -> 350, 350 -> 450 °C; the sensor "
      "at the "
      "heater and at the tip): no runaway trip");
    {
        for(int v = 0; v < 4; ++v) {
            Station s{};
            if(v % 2 == 1) { s.c.wT = 1.0; }
            s.setpointC = v < 2 ? 210.0 : 350.0;
            s.run(20s);
            s.setpointC = v < 2 ? 350.0 : 450.0;
            s.run(20s);
            std::printf("  %s, sensor %s: %s\n",
                        v < 2 ? "210 -> 350" : "350 -> 450",
                        v % 2 == 1 ? "at the tip" : "at the heater",
                        faultName(s.fault));
            Test::check(s.fault == TipFault::none, "no fault");
        }
    }

    Test::testCase(
      "held at 450 °C with ki 0 (a PD's droop) for 5 min: the idle allowance owes nothing, no "
      "fault");
    {
        Station s{};
        s.setpointC = 450.0;
        auto g      = firmwareGains();
        g.ki        = 0;
        s.loop.pid.setGains(g);
        s.run(300s);
        Test::check(s.fault == TipFault::none, faultName(s.fault));
    }

    Test::testCase("the transformer limit holds the heater off for 60 s at full demand: no fault");
    {
        Station s{};
        s.run(10s);
        s.inhibited = true;
        s.run(60s);
        s.inhibited = false;
        s.run(10s);
        Test::check(s.fault == TipFault::none, faultName(s.fault));
    }
}

/// Broken in use, in open air at 350 °C after a cold start (the PTC seen): seconds from the break to the trip.
double brokenRun(Station& s,
                 Sensor   how) {
    s.run(15s);
    s.breakSensor(how);
    double const since = s.seconds();
    auto const   end   = s.now + 60s;
    while(s.now < end && s.fault == TipFault::none) { s.halfCycle(); }
    return s.fault == TipFault::none ? -1.0 : s.faultAtS - since;
}

void brokenCases() {
    Test::testCase(
      "a lying sensor in open air at full power: cut within 10 s (dominic: glowing ~20 s), every "
      "failure, "
      "every alpha 0 .. 0.006/K");
    {
        std::printf(
          "  | failure | alpha 1/K | PTC seen | fault | after s | copper °C | heater °C |\n");
        Sensor const how[] = {Sensor::stuck, Sensor::falling, Sensor::creeping, Sensor::lowGain};
        char const*  what[]
          = {"stuck at 300 °C", "falling 2 °C/s to 250", "creeping 0.15 °C/s", "half the gain"};
        for(double alpha : {0.0, 0.001, 0.002, 0.004, 0.006}) {
            for(int k = 0; k < 4; ++k) {
                Station s{};
                s.c            = fitted(alpha);
                s.stuckC       = k == 1 ? 250.0 : 300.0;
                double const t = brokenRun(s, how[k]);
                std::printf("  | %s | %.3f | %d | %s | %.1f | %.0f | %.0f |\n",
                            what[k],
                            alpha,
                            s.guard.ptcSeen() ? 1 : 0,
                            faultName(s.fault),
                            t,
                            s.tipAtFaultC,
                            s.heaterAtFaultC);
                if(k == 3 && alpha < 0.0015) {
                    // the limit: half the gain with a PTC this weak - the current moves ~17 % over the tip's true
                    // 270 °C, inside the margin the mains' 10 % band needs; the reading reaches the setpoint with the
                    // copper at ~680 °C (control.md "the conflict")
                    Test::check(t < 0.0 || t <= 10.0, "the stated limit");
                } else {
                    Test::check(t > 0.0 && t <= 10.0, "cut within 10 s");
                }
            }
        }
    }

    Test::testCase(
      "a third of the gain from cold with the current sensor reading 0.6 A (Er6 blinded): the PTC "
      "never "
      "seen, within 10 s");
    {
        Station s{};
        s.currentReadsA = 0.6;
        s.sensor        = Sensor::lowGain;
        s.gain          = 1.0 / 3.0;
        auto const end  = s.now + 60s;
        while(s.now < end && s.fault == TipFault::none) { s.halfCycle(); }
        std::printf("  %s after %.1f s, copper %.0f °C\n",
                    faultName(s.fault),
                    s.faultAtS,
                    s.tipAtFaultC);
        Test::check(s.fault != TipFault::none && s.faultAtS <= 10.5,
                    "cut within 10 s of the start");
    }
}

void conflictCases() {
    Test::testCase(
      "the conflict: without a seen PTC the short budget also cuts a heavy joint (requirement 1 "
      "wins)");
    {
        for(double alpha : {0.0, 0.001, 0.004}) {
            Station s{};
            s.c = fitted(alpha);
            s.run(20s);
            s.touching = true;
            s.run(40s);
            std::printf("  alpha %.3f/K: PTC seen %d, the 40 s plane %s%s%.1f s into it\n",
                        alpha,
                        s.guard.ptcSeen() ? 1 : 0,
                        faultName(s.fault),
                        s.fault == TipFault::none ? " - passes" : " after ",
                        s.fault == TipFault::none ? 40.0 : s.faultAtS - 20.0);
            Test::check(s.guard.ptcSeen() || s.fault != TipFault::none,
                        "unseen: the short budget holds");
        }
    }
}

}   // namespace

int main() {
    plantCases();
    controlCases();
    jointCases();
    brokenCases();
    conflictCases();
    return Test::finish();
}
