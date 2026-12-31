// The heater's control in a closed loop: the firmware's PID once a frame, its fixed order of heat and reading, its tip
// guard (tests/HeaterLoop.hpp: Temp::adcCallback's order and code) against a two-node cartridge - a heater node with the
// thermocouple and the tip's copper, coupled, losses to the air and radiation from the copper, a sensor lag - and a joint
// touched to the tip. Simulated time only, fixed seeds.
//
// The plant is fitted to a C245 recorded on the station (2026-12-29, plans/jbc_measurement_control/fit_tip.py: 2 °C RMS
// over 35 s of heating, holding and cooling): 12.2 A peak cold, nearly no PTC, the reading ~0.3 s behind the heat. Also from
// that recording: the amplifier's floor at ~15 °C over the cold junction, and readings after a heated half-cycle that are
// wrong by tens of degrees (HeatFrame.hpp).
#include "Check.hpp"
#include "HeaterLoop.hpp"
#include "TipGuard.hpp"
#include "TipReading.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <numbers>

namespace {

struct SimClock {
    using duration   = std::chrono::microseconds;
    using rep        = duration::rep;
    using period     = duration::period;
    using time_point = std::chrono::time_point<SimClock>;
};

using Guard = TipGuard<SimClock::time_point>;
using namespace std::chrono_literals;

constexpr double sigma        = 5.67e-8;         // W / (m^2 K^4)
constexpr double floorC       = 15.0;            // the amplifier's, over the cold junction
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
    case TipFault::secondTool:       return "Er11";
    }
    return "?";
}

/// The cartridge: fit_tip.py's numbers.
struct Cartridge {
    double alpha{0.00006};   // 1/K: 12.24 A cold, 11.99 A at 330 °C
    double p20W{207.0};   // W at 24 V over 2.78 ohm (12.2 A peak), a fully heated half-cycle's mean
    double share{0.863};   // of it in the cartridge: 2.40 of 2.78 ohm
    double cH{0.638};      // J/K: heater
    double cT{0.762};      // J/K: tip copper
    double gHT{2.35};      // W/K between them
    double gH0{0.0011};    // W/K to the air from each
    double gT0{0.0011};
    double radEpsA{9.2e-4};   // m^2: emissivity x area
    double tauS{0.146};       // s: the thermocouple behind its point
    double wT{1.0};           // the sensor's point: 0 the heater node, 1 the tip
};

/// About twice the recorded one's heat capacity (a big blade).
Cartridge bigCartridge() {
    Cartridge c{};
    c.cH = 0.80;
    c.cT = 2.00;
    return c;
}

/// The C470 of the 24 V pulses of 2026-12-29: 5.92 A peak, ~6.5 °C a pulse of ~1.15 s; how the heat spreads in it is a guess.
Cartridge bigIron() {
    Cartridge c{};
    c.p20W    = 95.0;   // W at 24 V over 6.07 ohm
    c.share   = 0.95;
    c.cH      = 5.0;
    c.cT      = 10.5;
    c.gHT     = 8.0;
    c.gH0     = 0.01;
    c.gT0     = 0.01;
    c.radEpsA = 2.5e-3;
    c.tauS    = 0.25;
    return c;
}

/// A joint touched to the tip: a heat capacity behind a contact, losing to the board.
struct Joint {
    double c{60.0};   // J/K
    double g{
      0.6};   // W/K tip -> joint: more than the heater gives at 350 °C while the joint is cold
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
    double    noiseC{1.0};           // RMS per conversion after an unheated half-cycle
    double    heatedNoiseC{60.0};    // ... after a heated one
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
    bool                             lastHeated{false};
    bool                             lastHeatPositive{false};
    std::size_t                      idle{99};   // unheated half-cycles since the last heated one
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
    bool                             sawC470At48{false};
    double                           peak48A{};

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
        double const real  = std::max(ts - ambient, floorC);
        switch(sensor) {
        case Sensor::healthy: return real;
        case Sensor::stuck:   return stuckC;
        case Sensor::falling:
            brokenC = std::max(stuckC, brokenC - fallPerS * halfS);
            return brokenC;
        case Sensor::creeping:
            brokenC = std::min(setpointC - 10.0, brokenC + creepPerS * halfS);
            return brokenC;
        case Sensor::lowGain: return std::max((ts - ambient) * gain, floorC);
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
        // the amplifier's memory of the last heated half-cycle, by its polarity (measured, notes/bench.md)
        constexpr std::array<std::array<double, 7>, 2> memoryC{
          {{0.0, 0.1, 2.3, 1.7, 2.5, 1.1, 0.0}, {0.0, -5.3, -7.8, -2.8, -2.5, -1.5, 0.0}}
        };
        double const memory = sensor == Sensor::healthy && ts - ambient > floorC
                              ? memoryC[lastHeatPositive ? 1U : 0U][std::min(idle, std::size_t{6})]
                              : 0.0;
        // the holder's pulse puts the next reading on the amplifier's floor (channel 3, measured 2026-12-29)
        double const clean  = loop.frame.senseHolder() ? floorC : sensedC() + memory;
        double const counts = (clean + gauss() * (lastHeated ? heatedNoiseC : noiseC)) * countPerC;
        // the other connectors are empty
        auto const raw
          = loop.reads() != 1
            ? HeaterLoop<SimClock::time_point>::emptyRaw(positive)
            : static_cast<std::uint16_t>(std::clamp(std::round(counts), 0.0, rawFullScale));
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
        double const volts = loop.cartridge.on48() ? 2.0 * vRms : vRms;
        double const pFull = volts * volts / r;
        double const iPk   = std::numbers::sqrt2 * volts / r;
        double const amps  = heat ? (currentReadsA >= 0.0 ? currentReadsA : iPk) : 0.0;
        double const iRaw  = 1.67 * rawFullScale / 2.5 + (positive ? amps : -amps) * rawPerAmp
                           + gauss() * 0.027 * rawPerAmp;
        if(guard.currentSample(
             now + halfD / 2,
             static_cast<std::uint16_t>(std::clamp(std::round(iRaw), 0.0, rawFullScale)),
             heat,
             positive))
        {
            heat               = false;   // Temp::tripOff
            loop.frame.looking = false;
            loop.frame.reset();
        }
        loop.atPeak();
        if(heat && !loop.peak(guard)) { heat = false; }
        sawC470At48 = sawC470At48 || loop.cartridge.on48();
        if(heat && loop.cartridge.on48()) { peak48A = std::max(peak48A, iPk); }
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
        lastHeated = heat;
        idle       = heat ? 0 : idle + 1;
        if(heat) { lastHeatPositive = positive; }
        ++halfCycles;
        // the switch-on ~0.43 ms after the crossing (the tip conversion's end), off 0.6 ms before the next
        constexpr int sub = 10;
        double const  dt  = halfS / sub;
        for(int i = 0; i < sub; ++i) {
            double const t = (i + 0.5) * dt;
            double       p = 0.0;
            if(heat && t >= 430e-6 && t < halfS - 600e-6) {
                double const sn = std::sin(std::numbers::pi * t / halfS);
                p               = 2.0 * pFull * c.share * sn * sn;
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

void controlCases() {
    Test::testCase("the recorded C245 20 -> 350 °C: overshoot < 6 °C, no droop, no fault");
    {
        Station    s{};
        auto const h = s.heatUp(30s);
        std::printf("  reach %.2f s, overshoot %.1f °C, error %.2f °C\n",
                    h.reachS,
                    h.overC,
                    h.errC);
        // 4.7 s without the looks for a second tool (a frame without heat first and every 32)
        Test::check(h.reachS > 0.0 && h.reachS < 5.4, "reaches 345 °C within 5.4 s");
        Test::check(h.overC < 6.0, "overshoot below 6 °C");
        Test::check(std::fabs(h.errC) < 1.0, "no droop (the integral)");
        Test::check(s.fault == TipFault::none, faultName(s.fault));
        Test::check(s.guard.sensorTests() == 0,
                    "a normal heat-up is not interrupted by a sensor test");
    }

    Test::testCase("big cartridge 20 -> 450 °C: overshoot < 8 °C, no fault");
    {
        Station s{};
        s.c          = bigCartridge();
        s.setpointC  = 450.0;
        auto const h = s.heatUp(60s);
        std::printf("  reach %.2f s, overshoot %.1f °C, error %.2f °C, %u sensor tests\n",
                    h.reachS,
                    h.overC,
                    h.errC,
                    s.guard.sensorTests());
        Test::check(h.reachS > 0.0, "reaches 445 °C");
        Test::check(h.overC < 8.0, "overshoot below 8 °C");
        Test::check(s.fault == TipFault::none, faultName(s.fault));
    }

    Test::testCase(
      "setpoint steps, the sensor at the heater, 300 ms lag, 60 Hz: overshoot < 8 °C, no fault");
    {
        char const* what[]
          = {"200 -> 330", "350 -> 450", "sensor half way", "300 ms lag", "60 Hz", "20 -> 100"};
        for(int v = 0; v < 6; ++v) {
            Station s{};
            if(v == 0) { s.setpointC = 200.0; }
            if(v == 2) { s.c.wT = 0.5; }
            if(v == 3) { s.c.tauS = 0.3; }
            if(v == 4) { s.mainsHz = 60.0; }
            if(v == 5) { s.setpointC = 100.0; }
            if(v < 2) {
                s.run(20s);
                s.setpointC = v == 0 ? 330.0 : 450.0;
            }
            auto const h = s.heatUp(30s);
            std::printf("  %s: reach %.2f s, overshoot %.1f °C, error %.2f °C, %s\n",
                        what[v],
                        h.reachS,
                        h.overC,
                        h.errC,
                        faultName(s.fault));
            Test::check(h.overC < 8.0, "overshoot below 8 °C");
            Test::check(s.fault == TipFault::none, faultName(s.fault));
        }
    }

    Test::testCase("holding 200, 330 and 400 °C: the tip itself swings by less than 4 °C");
    {
        for(double const set : {200.0, 330.0, 400.0}) {
            Station s{};
            s.setpointC = set;
            s.run(20s);
            double low  = 1e9;
            double high = -1e9;
            double sum  = 0.0;
            for(int i = 0; i < 2000; ++i) {
                s.halfCycle();
                low  = std::min(low, s.tt);
                high = std::max(high, s.tt);
                sum += s.tt / 2000.0;
            }
            std::printf("  %.0f °C: the tip %.1f .. %.1f, mean %.1f °C over the cold junction\n",
                        set,
                        low - s.ambient,
                        high - s.ambient,
                        sum - s.ambient);
            Test::check(high - low < 4.0, "swings by less than 4 °C");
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
      "a 40 s ground plane at 350 °C that takes more than the heater gives: the sensor test finds "
      "the "
      "sensor alive every time, no fault");
    {
        char const* what[]
          = {"nominal", "sensor half way", "big", "small joint", "mains -10 %", "huge"};
        for(int v = 0; v < 6; ++v) {
            Station s{};
            if(v == 1) { s.c.wT = 0.5; }
            if(v == 2) { s.c = bigCartridge(); }
            if(v == 3) { s.joint.g = 0.3; }
            if(v == 5) { s.joint = Joint{.c = 600.0, .g = 1.0, .gLoss = 1.0}; }
            s.run(20s);
            if(v == 4) { s.vDriftPerS = -2.4 / 40.0; }   // over the 40 s
            auto const testsBefore  = s.guard.sensorTests();
            auto const heatedBefore = s.heated;
            s.touching              = true;
            double low              = 1e9;
            for(int i = 0; i < 4000; ++i) {
                s.halfCycle();
                low = std::min(low, s.readingC());
            }
            std::printf(
              "  %s: lowest reading %.0f °C, %.0f J into the plane, duty %.0f %%, %u sensor tests, "
              "%s\n",
              what[v],
              low,
              s.jointJ,
              static_cast<double>(s.heated - heatedBefore) / 40.0,
              s.guard.sensorTests() - testsBefore,
              faultName(s.fault));
            s.touching   = false;
            s.vDriftPerS = 0.0;
            s.run(20s);
            Test::check(s.fault == TipFault::none, faultName(s.fault));
        }
    }

    Test::testCase("lifted off a big plane at any moment: healthy, no fault");
    {
        int faults = 0;
        for(int tenths = 0; tenths < 120; ++tenths) {
            Station s{};
            s.joint = Joint{.c = 600.0, .g = 1.0, .gLoss = 1.0};
            s.run(15s);
            s.touching = true;
            s.run(std::chrono::milliseconds{100 * tenths});
            s.touching = false;
            s.run(15s);
            if(s.fault != TipFault::none) {
                ++faults;
                std::printf("  after %.1f s on it: %s\n", tenths / 10.0, faultName(s.fault));
            }
        }
        Test::check(faults == 0, "no moment trips");
    }

    Test::testCase("switched on with the cold tip already on a plane: no fault");
    {
        for(double g : {0.1, 0.3, 0.6}) {
            Station s{};
            s.joint.g  = g;
            s.touching = true;
            s.run(30s);
            std::printf("  %.1f W/K: reading %.0f °C after 30 s, %u sensor tests, %s\n",
                        g,
                        s.readingC(),
                        s.guard.sensorTests(),
                        faultName(s.fault));
            Test::check(s.fault == TipFault::none, faultName(s.fault));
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

/// Broken in use, in open air at 350 °C: seconds from the break to the trip.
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
      "a lying sensor in open air at full power: cut within 11 s, the tip below 700 °C");
    {
        std::printf("  | failure | fault | after s | copper °C | heater °C |\n");
        Sensor const how[] = {Sensor::stuck, Sensor::falling, Sensor::falling, Sensor::creeping};
        char const*  what[]
          = {"stuck at 300 °C", "falling 2 °C/s", "falling 8 °C/s", "creeping 0.15 °C/s"};
        for(int k = 0; k < 4; ++k) {
            Station s{};
            s.stuckC       = k == 0 ? 300.0 : 160.0;
            s.fallPerS     = k == 2 ? 8.0 : 2.0;
            double const t = brokenRun(s, how[k]);
            std::printf("  | %s | %s | %.1f | %.0f | %.0f |\n",
                        what[k],
                        faultName(s.fault),
                        t,
                        s.tipAtFaultC,
                        s.heaterAtFaultC);
            Test::check(t > 0.0 && t <= 11.0, "cut within 11 s");
            Test::check(s.tipAtFaultC < 700.0, "the tip below 700 °C");
        }
    }

    Test::testCase("too little gain from cold: a third cut within 6 s; half is the stated limit");
    {
        for(double gain : {0.0, 0.2, 1.0 / 3.0, 0.4, 0.5}) {
            Station s{};
            s.sensor       = Sensor::lowGain;
            s.gain         = gain;
            auto const end = s.now + 30s;
            while(s.now < end && s.fault == TipFault::none) { s.halfCycle(); }
            std::printf("  gain %.2f: %s after %.1f s, copper %.0f °C\n",
                        gain,
                        faultName(s.fault),
                        s.faultAtS,
                        s.fault == TipFault::none ? s.tt : s.tipAtFaultC);
            if(gain < 0.35) {
                Test::check(s.fault != TipFault::none && s.faultAtS <= 6.0, "cut within 6 s");
            }
        }
    }

    Test::testCase(
      "a third of the gain and the current sensor reading 0.6 A (Er6 blinded): within 16 s");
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
        Test::check(s.fault != TipFault::none && s.faultAtS <= 16.0, "cut within 16 s");
    }

    Test::testCase("a sensor that breaks in the middle of a joint: cut within 7 s");
    {
        Station s{};
        s.run(20s);
        s.touching = true;
        s.run(6s);
        s.stuckC = s.readingC();
        s.breakSensor(Sensor::stuck);
        double const since = s.seconds();
        s.run(10s);
        std::printf("  %s after %.1f s\n", faultName(s.fault), s.faultAtS - since);
        Test::check(s.fault == TipFault::slowRise && s.faultAtS - since <= 7.0, "Er2 within 7 s");
    }
}

void c470Cases() {
    Test::testCase("C470: named by its current, 48 V, heats up and holds without a fault");
    for(double const setpoint : {200.0, 350.0, 450.0}) {
        for(double const heavy : {0.7, 1.0, 1.4}) {
            for(double const spread : {0.5, 1.0, 2.0}) {
                Station s{};
                s.c = bigIron();
                s.c.cH *= heavy;
                s.c.cT *= heavy;
                s.c.gHT *= spread;
                s.vRms       = 25.4;
                s.setpointC  = setpoint;
                auto const h = s.heatUp(80s);
                std::printf(
                  "  %.0f °C, x%.1f heavy, x%.1f spread: reach %.1f s, overshoot %.1f, error %.2f "
                  "°C, %.1f A, %u "
                  "sensor tests, %s\n",
                  setpoint,
                  heavy,
                  spread,
                  h.reachS,
                  h.overC,
                  h.errC,
                  s.peak48A,
                  s.guard.sensorTests(),
                  faultName(s.fault));
                Test::check(s.sawC470At48 && s.loop.cartridge.type == ::Cartridge::Type::c470,
                            "a C470 on 48 V");
                Test::check(h.reachS > 0.0 && h.overC < 15.0, "reaches it, overshoot below 15 °C");
                Test::check(std::fabs(h.errC) < 3.0, "holds it");
                Test::check(s.fault == TipFault::none, faultName(s.fault));
                Test::check(s.worstNet <= 1, "no DC into the transformer");
            }
        }
    }

    Test::testCase(
      "C470: a dead sensor is cut, the tip below 200 °C from cold, below 600 °C in use");
    for(bool const inUse : {false, true}) {
        Station s{};
        s.c    = bigIron();
        s.vRms = 25.4;
        if(inUse) { s.run(40s); }
        double const from = s.seconds();
        s.stuckC          = inUse ? 320.0 : 15.0;
        s.sensor          = Sensor::stuck;
        s.run(60s);
        std::printf("  %s: %s after %.1f s, copper %.0f °C\n",
                    inUse ? "in use" : "from cold",
                    faultName(s.fault),
                    s.faultAtS - from,
                    s.tipAtFaultC);
        Test::check(s.fault != TipFault::none && latches(s.fault), "latched");
        Test::check(s.tipAtFaultC < (inUse ? 600.0 : 200.0), "cut in time");
        Test::check(!s.loop.cartridge.on48(), "back at 24 V");
    }

    Test::testCase("C470 on a big plane: no false latch");
    {
        Station s{};
        s.c     = bigIron();
        s.vRms  = 25.4;
        s.joint = Joint{.c = 400.0, .g = 1.5, .gLoss = 0.6};
        s.run(40s);
        s.touching = true;
        s.run(30s);
        s.touching = false;
        s.run(20s);
        std::printf("  %.0f J into the plane, %u sensor tests, %s\n",
                    s.jointJ,
                    s.guard.sensorTests(),
                    faultName(s.fault));
        Test::check(s.fault == TipFault::none, faultName(s.fault));
    }

    Test::testCase("a C245 never sees 48 V");
    {
        Station s{};
        s.run(20s);
        Test::check(!s.sawC470At48 && s.loop.cartridge.type == ::Cartridge::Type::c245,
                    "24 V, C245");
    }
}

}   // namespace

int main() {
    controlCases();
    c470Cases();
    jointCases();
    brokenCases();
    return Test::finish();
}
