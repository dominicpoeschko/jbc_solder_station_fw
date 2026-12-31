// Tweezers on channel 3 in a closed loop: src/Tweezers.hpp (its frame, both arms' PID and tip guard) against two
// simulated C120 and a joint both can hold. Simulated time only, fixed seeds.
//
// Measured (2026-12-29, plans/jbc_tweezers_48v): 1.976 ohm a cartridge, the wires' resistance, the ACS725's and the ADC's
// clipping, what the holder's pulse does to a reading with one tip switch closed (with a C245), what a heated half-cycle
// leaves in the next readings (a C245 too), an empty connector's readings.
// GUESSED, no C120 was heated yet: its heat capacities, how the heat spreads, the thermocouple's lag and scale. Every case
// that matters therefore runs with a cartridge half and twice as heavy too.
#include "Tweezers.hpp"

#include "Check.hpp"
#include "HeaterLoop.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <numbers>
#include <optional>
#include <utility>

namespace {

struct SimClock {
    using duration   = std::chrono::microseconds;
    using rep        = duration::rep;
    using period     = duration::period;
    using time_point = std::chrono::time_point<SimClock>;
};

using Tool  = Tweezers::Pair<HeaterPid, SimClock::time_point>;
using Guard = TipGuard<SimClock::time_point>;
using Tweezers::Arm;
using Tweezers::Input;
using namespace std::chrono_literals;

constexpr double sigma  = 5.67e-8;   // W / (m^2 K^4)
constexpr double floorC = 15.0;      // the amplifier's, over the cold junction
/// The station's (calibrated 2026-12-29): 0.010109 °C a count, 20.03 °C. The offset lifts the amplifier's floor to 32 °C.
constexpr TipReading::Calibration calibration{
  .perCount = TipReading::PerCount{std::uint16_t{33'126}, TipReading::centiDegCQ15},
  .offset   = TipReading::Offset{  std::int16_t{2'003},    TipReading::centiDegC}
};

constexpr double degreePerCount = 0.0101093;
constexpr double offsetC        = 20.03;
constexpr double rawFloor       = 1'200.0;   // median of the recorded ones, 1180 .. 1830

/// The conversion that reads as `c`.
double counts(double c) { return std::max((c - offsetC) / degreePerCount, rawFloor); }

constexpr double rawFullScale = 65520.0;
double const     rawPerAmp
  = safetyConfig::currentRawPerAmp.numerical_value_in(mp_units::one / mp_units::si::ampere);

enum class Sensor : std::uint8_t { healthy, stuck, lowGain };

/// Fitted 2026-12-29 to a recorded run to 200 and 300 °C, both arms, every heat pulse put in (plans/jbc_tweezers_48v,
/// station/fit_c120.py): 2.6 °C RMS over it. The thermocouple is nearer to the heater than the tip is: a reading jumps by
/// ~9 °C with every half-cycle, the tip by a third of that.
struct Tip {
    double cH{0.096};   // J/K: heater
    double cT{0.298};   // J/K: tip
    double gHT{1.31};   // W/K between them
    double gAir{0.022};
    double radEpsA{1.2e-4};   // m^2
    double tauS{0.055};
    double seesHeater{0.64};   // of the thermocouple; the rest is the tip

    bool   plugged{true};
    bool   heaterOpen{false};
    Sensor sensor{Sensor::healthy};
    double stuckC{floorC};
    double gain{1.0};

    double th{20.0};
    double tt{20.0};
    double ts{20.0};

    [[nodiscard]] double sensedC() const {
        double const real = std::max(ts - 20.0, floorC);
        switch(sensor) {
        case Sensor::healthy: return real;
        case Sensor::stuck:   return stuckC;
        case Sensor::lowGain: return std::max((ts - 20.0) * gain, floorC);
        }
        return 0.0;
    }

    void heavier(double times) {
        cH *= times;
        cT *= times;
    }
};

/// What both arms hold: a heat capacity, losing to the board.
struct Joint {
    double              c{3.0};        // J/K
    double              g{0.08};       // W/K from each touching arm
    double              gLoss{0.02};   // W/K
    double              t{25.0};
    std::array<bool, 2> touched{};
};

struct Station {
    static constexpr double halfS   = 0.01;
    static constexpr double ohm     = 1.976;
    static constexpr double loopOhm = ohm + 0.55;   // handle and station wires, the transformer
    static constexpr double diodeV  = 0.9;

    static constexpr double peakA = ((std::numbers::sqrt2 * 24.0) - diodeV) / loopOhm;
    static constexpr double pulseJ
      = peakA * peakA * ohm / 2.0 * halfS;   // one half-cycle in a cartridge

    HeaterPid          pidA{firmwareGains()};   // the one-tip loop's
    Guard              guardA{};
    Tool               tool{pidA, guardA, firmwareGains()};
    std::array<Tip, 2> tips{};
    Joint              joint{};
    double             setpointC{184.0};   // as read (Tweezers::Scale): really 350 °C
    bool               allowed{true};
    bool               secondTool{false};   // a cartridge in connector 1
    std::optional<Arm> shorted{};           // this arm's tip switch and the common one never open
    bool (*noPeak)(std::uint32_t slot){nullptr};   // the slots whose peak is lost
    bool               mislabelled{false};   // the half-waves the other way round than armBPositive
    double             ripple{1.0};          // of the half-wave shift measured
    bool               oneTip{false};        // a C245 in J9 instead: on arm A's pins, no diodes
    bool               pin4Open{false};      // ... and arm B's pin reads open (seen with a C470)
    bool               noTip{false};         // ... and the handle has no tip in it
    std::optional<Arm> tipShorted{};         // only its tip switch never opens
    SimClock::time_point now{};
    bool                 positive{true};
    Input                input{Input::armA};
    std::uint32_t        sincePulse{99};
    std::uint32_t        idle{99};
    bool                 heatPositive{false};
    std::uint32_t        lcg{4711};

    std::array<std::uint32_t, 2> heated{};
    std::uint32_t                halfCycles{};
    std::uint32_t                wrongHalfWave{};
    std::uint32_t                heatInOthersTest{};
    std::int32_t                 net{};
    std::int32_t                 worstNet{};
    double                       dcA{};   // the transformer's mean current over ~1 s
    double                       worstDcA{};
    TipFault                     sawFault{TipFault::none};
    double                       faultAtS{-1.0};
    std::array<double, 2>        tipAtFaultC{};
    std::array<double, 2>        highestC{};

    [[nodiscard]] double seconds() const {
        return std::chrono::duration<double>(now.time_since_epoch()).count();
    }

    [[nodiscard]] Tip& tip(Arm arm) { return tips[Tweezers::index(arm)]; }

    double gauss() {
        double sum = 0.0;
        for(int i = 0; i < 12; ++i) {
            lcg = lcg * 1'664'525U + 1'013'904'223U;
            sum += static_cast<double>(lcg >> 8U) / static_cast<double>(1U << 24U);
        }
        return sum - 6.0;
    }

    [[nodiscard]] std::uint16_t empty() const {
        return static_cast<std::uint16_t>(positive ? 65'520 : 1'200);
    }

    /// The conversion at this crossing: whatever the amplifier has been on since the last peak.
    std::uint16_t conversion() {
        if(input == Input::channel1 || input == Input::channel2) {
            if(input == Input::channel2 || !secondTool) { return empty(); }
            // with both arms empty the shell and COM wires hang on nothing: only through its own tip switch
            if(((!tips[0].plugged && !tips[1].plugged) || noTip) && tool.scanned() != 1) {
                return empty();
            }
            return static_cast<std::uint16_t>(counts(25.0 + gauss()));
        }
        Tip const& t = tips[input == Input::armA ? 0 : 1];
        if(!t.plugged) { return empty(); }
        if(
          oneTip) {   // measured: the positive half-wave 12 °C lower, 48 on a hot tip, pin 4 the floor or open
            if(input == Input::armB) {
                return pin4Open ? empty() : static_cast<std::uint16_t>(counts(13.0 + gauss()));
            }
            if(noTip) { return 65'520; }
            return static_cast<std::uint16_t>(counts(t.sensedC()
                                                     + (positive             ? 0.0
                                                        : t.sensedC() > 60.0 ? 48.0
                                                                             : 12.0)
                                                     + gauss()));
        }
        // the pulse: the floor for two crossings, about half until the sixth, right from the tenth on
        double const share = sincePulse <= 2 ? 0.0
                           : sincePulse <= 6 ? 0.55
                           : sincePulse < 10 ? 0.55 + 0.45 * (sincePulse - 6) / 4.0
                                             : 1.0;
        constexpr std::array<std::array<double, 7>, 2> memoryC{
          {{0.0, 0.1, 2.3, 1.7, 2.5, 1.1, 0.0}, {0.0, -5.3, -7.8, -2.8, -2.5, -1.5, 0.0}}
        };
        bool const   alive  = t.sensor != Sensor::stuck;
        double const memory = alive ? memoryC[heatPositive ? 1U : 0U][std::min(idle, 6U)] : 0.0;
        // measured 2026-12-29 (runs/arms_frames_200_300.txt): after arm A's heat, with none of arm B's since, the lower half-wave
        // reads the floor for five crossings and is right at the seventh
        if(alive && ripple > 0.0 && heatPositive && !positive && idle <= 4) {
            return static_cast<std::uint16_t>(1'600 + gauss() * 20.0);
        }
        // the same recording: the diodes shift the reading by the half-wave, both arms' alike; the amplifier's floor cuts it off
        double const shift
          = alive ? (positive ? 1.0 : -1.0) * (input == Input::armA ? 62.0 : 67.0) * ripple : 0.0;
        double const c = std::max(t.sensedC() * share + memory + shift, 0.0)
                       + gauss()
                           * (idle == 0   ? 60.0
                              : idle < 11 ? 2.5
                                          : 1.0);
        return static_cast<std::uint16_t>(std::clamp(std::round(counts(c)), 0.0, rawFullScale));
    }

    void halfCycle() {
        ++sincePulse;
        auto const raw = conversion();
        auto       arm = tool.crossing(now,
                                       raw,
                                       calibration,
                                       TipReading::degrees(static_cast<std::int32_t>(setpointC)),
                                       positive != mislabelled,
                                       allowed,
                                       false);
        if(arm && *arm != (positive ? Arm::a : Arm::b)) { ++wrongHalfWave; }
        if(arm && tool.side(Tool::opposite(*arm)).guard.testing()) { ++heatInOthersTest; }

        // the arms' diodes: A conducts in the positive half-waves, B in the negative ones
        Arm const conducts = positive ? Arm::a : Arm::b;
        // the other half-wave: through both shells and the other arm's diode
        bool const   throughShells = tips[0].plugged && tips[1].plugged;
        bool const   on      = ((arm && (*arm == conducts || throughShells)) || shorted == conducts)
                            && tip(conducts).plugged && !tip(conducts).heaterOpen;
        double const signedA = on ? (positive ? peakA : -peakA) : 0.0;
        double const iRaw
          = 1.67 * rawFullScale / 2.5 + signedA * rawPerAmp + gauss() * 0.027 * rawPerAmp;
        // a half-cycle whose peak never came: no current conversion, the amplifier stays
        bool const peak = noPeak == nullptr || !noPeak(tool.frame.slot);
        if(peak
           && tool.current(
             now + 5ms,
             static_cast<std::uint16_t>(std::clamp(std::round(iRaw), 0.0, rawFullScale)),
             arm,
             positive != mislabelled))
        {
            arm = std::nullopt;
        }
        if(peak) { input = tool.changeover(); }
        if(peak && tool.frame.senseHolder()) { sincePulse = 0; }

        if(tool.fault() != TipFault::none && sawFault == TipFault::none) {
            sawFault    = tool.fault();
            faultAtS    = seconds();
            tipAtFaultC = {tips[0].tt, tips[1].tt};
        }

        std::array<double, 2> heatJ{};
        bool const heats = (arm.has_value() || shorted == conducts) && tip(conducts).plugged
                        && !tip(conducts).heaterOpen;
        if(heats) {
            heatJ[Tweezers::index(conducts)] = pulseJ * 0.95;
            // through both thermocouples and the other arm's diode
            if(tipShorted && *tipShorted != conducts) {
                heatJ[Tweezers::index(*tipShorted)] = heatJ[Tweezers::index(conducts)];
            }
            ++heated[Tweezers::index(conducts)];
            net += positive ? 1 : -1;
            worstNet     = std::max(worstNet, std::abs(net));
            heatPositive = positive;
            idle         = 0;
        } else {
            ++idle;
        }
        ++halfCycles;
        double const meanA = heats ? (positive ? 1.0 : -1.0) * peakA * 2.0 / std::numbers::pi : 0.0;
        dcA += (meanA - dcA) / 100.0;
        worstDcA = std::max(worstDcA, std::abs(dcA));
        warm(heatJ);
        positive = !positive;
        now += 10ms;
    }

    void warm(std::array<double,
                         2> const& heatJ) {
        constexpr int sub = 10;
        double const  dt  = halfS / sub;
        for(int n = 0; n < sub; ++n) {
            double toJoint = 0.0;
            for(std::size_t i = 0; i < 2; ++i) {
                Tip&         t   = tips[i];
                double const qHT = t.gHT * (t.th - t.tt);
                double const qJ  = joint.touched[i] ? joint.g * (t.tt - joint.t) : 0.0;
                double const rad
                  = t.radEpsA * sigma * (std::pow(t.tt + 273.15, 4.0) - std::pow(293.15, 4.0));
                t.th += (heatJ[i] / sub - dt * qHT) / t.cH;
                t.tt += dt * (qHT - t.gAir * (t.tt - 20.0) - rad - qJ) / t.cT;
                t.ts += dt * (t.seesHeater * t.th + (1.0 - t.seesHeater) * t.tt - t.ts) / t.tauS;
                toJoint += qJ;
                highestC[i] = std::max(highestC[i], t.tt);
            }
            joint.t += dt * (toJoint - joint.gLoss * (joint.t - 25.0)) / joint.c;
        }
    }

    void run(std::chrono::milliseconds d) {
        auto const end = now + d;
        while(now < end) { halfCycle(); }
    }

    struct Course {
        std::array<double, 2> reachS{-1.0, -1.0};   // within 5 °C of the setpoint
        std::array<double, 2> overC{};   // the tip itself, over the setpoint and the cold junction
        std::array<double, 2> errC{};    // the mean error of the last 5 s
        std::array<double, 2> rippleC{};   // the tip's span in them
    };

    Course watch(std::chrono::seconds total) {
        Course                c{};
        std::array<double, 2> low{1e9, 1e9};
        std::array<double, 2> high{-1e9, -1e9};
        double const          startS = seconds();
        int                   n      = 0;
        auto const            end    = now + total;
        while(now < end) {
            halfCycle();
            for(std::size_t i = 0; i < 2; ++i) {
                double const over = tips[i].tt - 20.0 - setpointC;
                if(c.reachS[i] < 0.0 && over >= -5.0) { c.reachS[i] = seconds() - startS; }
                c.overC[i] = std::max(c.overC[i], over);
                if(end - now < 5s) {
                    c.errC[i] += over;
                    low[i]  = std::min(low[i], over);
                    high[i] = std::max(high[i], over);
                }
            }
            if(end - now < 5s) { ++n; }
        }
        for(std::size_t i = 0; i < 2; ++i) {
            c.errC[i] /= std::max(n, 1);
            c.rippleC[i] = high[i] - low[i];
        }
        return c;
    }
};

void print(char const*            what,
           Station const&         s,
           Station::Course const& c) {
    std::printf(
      "  %-26s A %.1f s +%.1f %+.1f ~%.1f | B %.1f s +%.1f %+.1f ~%.1f | net %d, tests %u/%u, Er%d "
      "at %.1f s "
      "(%.0f/%.0f C), %.1f A DC\n",
      what,
      c.reachS[0],
      c.overC[0],
      c.errC[0],
      c.rippleC[0],
      c.reachS[1],
      c.overC[1],
      c.errC[1],
      c.rippleC[1],
      s.worstNet,
      s.tool.arms[0].guard.sensorTests(),
      s.tool.arms[1].guard.sensorTests(),
      static_cast<int>(s.sawFault),
      s.faultAtS,
      s.tipAtFaultC[0],
      s.tipAtFaultC[1],
      s.worstDcA);
}

}   // namespace

int main() {
    using Test::check;
    using Test::testCase;

    testCase("the frame: who is read, when the holder is sensed, who is heated");
    {
        Tweezers::Frame              f{};
        bool                         positive = false;
        std::array<std::uint32_t, 2> heats{};
        for(std::uint32_t i = 0; i < 2 * Tweezers::Frame::length; ++i) {
            f.crossing();
            positive = !positive;
            check(f.slot == i % Tweezers::Frame::length, "the first crossing begins a frame");
            check((f.reading() == Arm::a) == (f.slot == 0)
                    && (f.reading() == Arm::b) == (f.slot == 1),
                  "one reading an arm and frame");
            if(auto const arm = f.reading()) { f.begin(*arm, Tweezers::Frame::whole); }
            if(auto const arm = f.due(positive)) {
                check(f.slot >= 1 && f.slot <= 5, "five idle half-cycles before arm A's reading");
                check(*arm == Tweezers::armOf(positive), "its own half-wave");
                f.heated(*arm);
                ++heats[Tweezers::index(*arm)];
            }
        }
        check(heats[0] == 5 && heats[1] == 5,
              "full power: 2 and 3 half-cycles in turn, the same for both");
        f.looking = true;
        f.owed    = {4000, 4000};
        for(f.slot = 0; f.slot < Tweezers::Frame::length; ++f.slot) {
            check(!f.due(true) && !f.due(false) && !f.senseHolder(),
                  "a look has no heat and no pulse");
        }
    }

    testCase("both arms heat up and hold, three weights");
    for(double const weight : {0.5, 1.0, 2.0}) {
        for(double const set :
            {107.0, 160.0, 236.0}) {   // as read (Tweezers::Scale): really 200, 300, 450 °C
            Station s{};
            s.setpointC = set;
            for(auto& t : s.tips) { t.heavier(weight); }
            auto const c = s.watch(25s);
            char       what[48];
            std::snprintf(what, sizeof what, "weight %.1f, %.0f C", weight, set);
            print(what, s, c);
            check(s.sawFault == TipFault::none, "no fault");
            check(s.wrongHalfWave == 0, "every arm in its own half-wave");
            for(std::size_t i = 0; i < 2; ++i) {
                // 0.6 s of it: finding out that it is tweezers
                check(c.reachS[i] > 0.0 && c.reachS[i] < 15.5, "at the setpoint in 15.5 s");
                check(c.overC[i] < 25.0, "less than 25 C over it");
                check(std::abs(c.errC[i]) < 8.0, "held within 8 C");
                // one half-cycle is 1.6 J: 8 °C in the lightest
                check(c.rippleC[i] < (weight < 1.0 ? 28.0 : 12.0), "quietly");
            }
        }
    }

    testCase("full power: below the 40 W a C120 is rated");
    {
        Station s{};
        s.setpointC = 450.0;
        for(auto& t : s.tips) { t.heavier(2.0); }
        // the share of the frames alone: the sensor's test would take some of it (PulseResponse.hpp)
        auto const untested = [&](std::chrono::milliseconds d) {
            for(auto const end = s.now + d; s.now < end;) {
                for(auto& a : s.tool.arms) { a.sensor.forget(); }
                s.halfCycle();
            }
        };
        untested(3s);
        auto const before = s.heated;
        untested(3520ms);   // 32 frames: one of them a look
        for(std::size_t i = 0; i < 2; ++i) {
            double const watts = (s.heated[i] - before[i]) * Station::pulseJ / 3.52;
            std::printf("  %.0f W\n", watts);
            check(watts > 30.0 && watts < 40.0, "30 to 40 W");
        }
    }

    testCase("unequal arms: one twice, one half as heavy");
    {
        Station s{};
        s.tips[0].heavier(2.0);
        s.tips[1].heavier(0.5);
        auto const c = s.watch(25s);
        print("2.0 / 0.5", s, c);
        check(s.sawFault == TipFault::none && std::abs(c.errC[0]) < 8.0
                && std::abs(c.errC[1]) < 8.0,
              "each has its own control");
    }

    testCase("a joint: one arm, both arms, small to too big");
    for(double const mass : {0.5, 3.0, 20.0, 1000.0}) {
        for(bool const both : {false, true}) {
            Station s{};
            s.run(10s);
            s.joint.c       = mass;
            s.joint.gLoss   = mass > 100.0 ? 1.0 : 0.02;
            s.joint.g       = mass > 10.0 ? 0.3 : 0.08;
            s.joint.touched = {true, both};
            auto const c    = s.watch(60s);
            char       what[48];
            std::snprintf(what, sizeof what, "%.1f J/K, %s", mass, both ? "both" : "arm A");
            print(what, s, c);
            check(s.sawFault == TipFault::none, "a joint is no fault");
            check(s.heatInOthersTest == 0, "an arm waits for the other one's sensor test");
            s.joint.touched = {};
            auto const back = s.watch(15s);
            check(s.sawFault == TipFault::none && back.overC[0] < 45.0 && back.overC[1] < 45.0,
                  "nor is letting go, and it does not shoot over");
        }
    }

    testCase("cold tips straight onto a big joint");
    for(double const g : {0.05, 0.15, 0.3, 0.6}) {
        Station s{};
        s.joint = Joint{
          .c       = 60.0,
          .g       = g,
          .gLoss   = 0.15,
          .t       = 25.0,
          .touched = {true, true}
        };
        auto const c = s.watch(60s);
        char       what[48];
        std::snprintf(what, sizeof what, "%.2f W/K", g);
        print(what, s, c);
        check(s.sawFault == TipFault::none, "no fault");
    }

    testCase(
      "many joints, both arms on them, from cold and from the setpoint: a living sensor never "
      "trips");
    for(double const mass : {0.5, 2.0, 8.0, 16.0, 60.0}) {
        for(double const g : {0.1, 0.5, 1.0}) {
            for(double const loss : {0.02, 0.1, 0.5}) {
                for(bool const hot : {false, true}) {
                    for(double const weight : {0.5, 1.0, 2.0}) {
                        if(weight > 1.0 && !hot) {
                            continue;
                        }   // from cold it may be taken for a weak sensor (Er6)
                        Station s{};
                        // the tips differ, the heater does not: its weight is fitted (Tip), and it is what a sensor's answer depends on
                        for(auto& t : s.tips) { t.cT *= weight; }
                        if(hot) { s.run(10s); }
                        s.joint = Joint{
                          .c       = mass,
                          .g       = g,
                          .gLoss   = loss,
                          .t       = 25.0,
                          .touched = {true, true}
                        };
                        s.run(40s);
                        if(!check(s.sawFault == TipFault::none, "no fault")) {
                            std::printf(
                              "    %.1f J/K, %.1f and %.2f W/K, weight %.1f, %s: Er%d at %.1f s\n",
                              mass,
                              g,
                              loss,
                              weight,
                              hot ? "hot" : "cold",
                              static_cast<int>(s.sawFault),
                              s.faultAtS);
                        }
                    }
                }
            }
        }
    }

    testCase("a dead, a stuck, a weak sensor: latched, both arms off, neither tip burnt");
    for(double const weight : {0.5, 1.0, 2.0}) {
        for(std::size_t const arm : {std::size_t{0}, std::size_t{1}}) {
            for(int kind = 0; kind < 4; ++kind) {
                Station s{};
                for(auto& t : s.tips) { t.heavier(weight); }
                // found to be tweezers while the sensor was still right, 0.6 s at least
                s.run(kind == 1 || kind == 2 ? 10'000ms : 600ms);
                Tip& t                           = s.tips[arm];
                t.sensor                         = kind == 3 ? Sensor::lowGain : Sensor::stuck;
                t.gain                           = 1.0 / 3.0;
                t.stuckC                         = kind == 0 ? floorC : kind == 1 ? floorC : 160.0;
                double const                from = s.seconds();
                auto const                  c    = s.watch(60s);
                char                        what[48];
                static constexpr std::array names{"dead, cold",
                                                  "dead, hot",
                                                  "stuck at 160",
                                                  "third gain"};
                std::snprintf(what,
                              sizeof what,
                              "%s %c x%.1f",
                              names[static_cast<std::size_t>(kind)],
                              arm == 0 ? 'A' : 'B',
                              weight);
                print(what, s, c);
                std::printf("    after %.1f s, highest %.0f C\n",
                            s.faultAtS - from,
                            s.highestC[arm]);
                // A third of the signal on a heater half as heavy answers like two thirds on the real one: not told from a healthy
                // one. The heater's weight is no guess any more (Tip: fitted to both arms' recordings).
                if(kind == 3 && weight < 1.0) { continue; }
                check(s.tool.latched(), "latched");
                // stuck or weak, on a light, hot tip: the worst
                check(s.highestC[arm] < 600.0, "the tip below 600 C");
                auto const before = s.heated;
                s.run(5s);
                check(s.heated == before, "nothing heats any more");
            }
        }
    }

    testCase(
      "a weak sensor in air: latched at the setpoints used, before the tip can glow for long");
    for(double const gain : {0.25, 1.0 / 3.0}) {
        for(double const heater : {0.85, 1.0, 1.2}) {
            for(double const tipMass : {1.0, 2.0}) {
                for(double const setpoint : {120.0, 184.0, 225.0}) {
                    for(auto const after : {600ms, 10'000ms, 25'000ms}) {
                        Station s{};
                        for(auto& t : s.tips) {
                            t.cH *= heater;
                            t.cT *= tipMass;
                        }
                        s.setpointC = setpoint;
                        s.run(after);
                        s.tips[0].sensor  = Sensor::lowGain;
                        s.tips[0].gain    = gain;
                        double const from = s.seconds();
                        s.run(70s);
                        // at 238 °C, the lowest here, little heat is too much: it takes longer. Below that it is not asked at all
                        // (PulseResponse::startAbove, the amplifier's floor)
                        // a test needs a reading of 120: at a quarter of the signal the tip is four times that. Without the test it
                        // stayed at the multiple of the setpoint for ever
                        if(!check(s.tool.latched()
                                    && s.faultAtS - from < (setpoint < 150.0 ? 60.0 : 20.0)
                                    && s.highestC[0] < (gain < 0.3 ? 580.0 : 520.0),
                                  "latched in time"))
                        {
                            std::printf(
                              "    gain %.2f, heater x%.2f, tip x%.0f, %.0f C, after %.1f s: Er%d "
                              "after "
                              "%.1f s, highest %.0f\n",
                              gain,
                              heater,
                              tipMass,
                              setpoint,
                              std::chrono::duration<double>(after).count(),
                              static_cast<int>(s.sawFault),
                              s.faultAtS - from,
                              s.highestC[0]);
                        }
                    }
                }
            }
        }
    }

    testCase(
      "a healthy sensor is asked in a joint and answers; in air at the setpoint hardly ever");
    {
        Station air{};
        air.run(60s);
        auto const asked = [](Station const& s) {
            return s.tool.arms[0].sensor.tests() + s.tool.arms[1].sensor.tests();
        };
        std::printf("  in air %u in 60 s\n", asked(air));
        check(asked(air) <= 1 && air.sawFault == TipFault::none, "left alone in air");
        Station joint{};
        joint.run(10s);
        joint.joint = Joint{
          .c       = 16.0,
          .g       = 0.1,
          .gLoss   = 0.1,
          .t       = 25.0,
          .touched = {true, true}
        };
        joint.run(60s);
        std::printf("  in a joint %u in 60 s, %.1f and %.1f C a half-cycle\n",
                    asked(joint),
                    TipReading::count(joint.tool.arms[0].sensor.last()) / 100.0,
                    TipReading::count(joint.tool.arms[1].sensor.last()) / 100.0);
        check(asked(joint) >= 2 && joint.sawFault == TipFault::none, "asked, and no fault");
        for(auto const& a : joint.tool.arms) {
            check(TipReading::count(a.sensor.last()) > PulseResponse::aliveFrom, "far from weak");
        }
    }

    testCase("a big cold copper plane: never a fault, and most of the power gets there");
    for(double const g : {0.3, 0.8, 1.2, 2.0, 3.0}) {
        for(double const copperC : {25.0, 60.0}) {
            Station s{};
            s.run(10s);
            s.joint = Joint{
              .c       = 400.0,
              .g       = g,
              .gLoss   = 0.3,
              .t       = copperC,
              .touched = {true, true}
            };
            auto const before = s.heated;
            s.run(40s);
            // measured 2026-12-29: 20 of 36 W, the guard asked every 1.5 s and paused both arms for 1 s
            double const watts = (s.heated[0] - before[0]) * Station::pulseJ / 40.0;
            std::printf("  %.1f W/K, %.0f C: %.0f W, Er%d\n",
                        g,
                        copperC,
                        watts,
                        static_cast<int>(s.sawFault));
            check(s.sawFault == TipFault::none && watts > 26.0, "no fault, over 26 W an arm");
        }
    }

    testCase("tapping a big cold plane, once in 4 s: no fault in a minute");
    for(double const mass : {16.0, 60.0}) {
        for(double const g : {0.1, 0.5, 1.0}) {
            for(double const setpoint : {110.0, 184.0, 225.0}) {
                Station s{};
                s.setpointC = setpoint;
                s.run(5s);
                s.joint = Joint{
                  .c       = mass,
                  .g       = g,
                  .gLoss   = 0.1,
                  .t       = 25.0,
                  .touched = {false, false}
                };
                for(int n = 0; n < 14; ++n) {
                    s.joint.touched = {true, true};
                    s.run(2'400ms);
                    s.joint.touched = {false, false};
                    s.run(1'600ms);
                }
                if(!check(s.sawFault == TipFault::none, "no fault")) {
                    std::printf("    %.0f J/K, %.1f W/K, %.0f C: Er%d at %.1f s\n",
                                mass,
                                g,
                                setpoint,
                                static_cast<int>(s.sawFault),
                                s.faultAtS);
                }
            }
        }
    }

    testCase("cartridges pulled and put back: held, back by itself");
    for(int which = 1; which <= 3; ++which) {
        Station s{};
        s.run(10s);
        for(std::size_t i = 0; i < 2; ++i) {
            if((which >> i & 1) != 0) { s.tips[i].plugged = false; }
        }
        s.run(3s);
        check(s.sawFault != TipFault::none && !s.tool.latched(), "seen, held, not latched");
        auto const before = s.heated;
        s.run(20s);
        check(!s.tool.latched(), "for 20 s as well");
        check(s.heated[0] - before[0] < 25 && s.heated[1] - before[1] < 25,
              "no heat but the probes");
        for(auto& t : s.tips) { t = Tip{}; }
        s.run(20s);
        std::printf("  pulled %d: Er%d after %.1f s, then %.0f / %.0f C\n",
                    which,
                    static_cast<int>(s.sawFault),
                    s.faultAtS - 10.0,
                    s.tips[0].tt - 20.0,
                    s.tips[1].tt - 20.0);
        check(s.tool.fault() == TipFault::none && std::abs(s.tips[0].tt - 20.0 - s.setpointC) < 12.0
                && std::abs(s.tips[1].tt - 20.0 - s.setpointC) < 12.0,
              "both back at the setpoint");
    }

    testCase("no heater current, the thermocouples fine: Er7, its probes find the heater again");
    for(int which = 1; which <= 3; ++which) {
        Station s{};
        for(std::size_t i = 0; i < 2; ++i) { s.tips[i].heaterOpen = (which >> i & 1) != 0; }
        s.run(20s);
        check(s.sawFault == TipFault::noCurrent && !s.tool.latched(), "Er7, held");
        check(s.heated[0] + s.heated[1] < 25, "the other arm waits");
        for(auto& t : s.tips) { t.heaterOpen = false; }
        s.run(20s);
        check(s.tool.fault() == TipFault::none && std::abs(s.tips[0].tt - 20.0 - s.setpointC) < 12.0
                && std::abs(s.tips[1].tt - 20.0 - s.setpointC) < 12.0,
              "back by themselves");
    }

    testCase("a switch that does not open: Er9");
    for(Arm const arm : {Arm::a, Arm::b}) {
        Station s{};
        s.run(10s);
        s.shorted = arm;
        s.run(2s);
        std::printf("  Er%d after %.2f s\n", static_cast<int>(s.sawFault), s.faultAtS - 10.0);
        check(s.sawFault == TipFault::stuckOn && s.tool.latched() && s.faultAtS < 10.5,
              "latched in 0.5 s");
    }

    testCase("only a tip switch does not open: its arm gets the other one's heat too");
    for(Arm const arm : {Arm::a, Arm::b}) {
        Station s{};
        s.tipShorted = arm;
        auto const c = s.watch(60s);
        print(arm == Arm::a ? "A's" : "B's", s, c);
        check(s.highestC[Tweezers::index(arm)] < 750.0, "bounded");
    }

    testCase("a second tool in connector 1: Er11 before any heat, and while heating");
    {
        Station s{};
        s.secondTool = true;
        s.run(10s);
        check(s.heated[0] + s.heated[1] == 0 && s.tool.fault() == TipFault::secondTool,
              "nothing heats");
        s.secondTool = false;
        s.run(20s);
        check(s.tool.fault() == TipFault::none && std::abs(s.tips[0].tt - 20.0 - s.setpointC) < 12.0
                && std::abs(s.tips[1].tt - 20.0 - s.setpointC) < 12.0,
              "gone: it heats");
        s.secondTool    = true;
        double const at = s.seconds();
        while(s.tool.fault() == TipFault::none && s.seconds() < at + 10.0) { s.halfCycle(); }
        std::printf("  plugged in at temperature: seen after %.2f s\n", s.seconds() - at);
        check(s.tool.fault() == TipFault::secondTool && s.seconds() - at < 4.0, "seen in 4 s");
    }

    testCase("a second tool plugged in while a fault holds: looked for before the next heat");
    for(int late = 0; late < 40; ++late) {
        Station s{};
        s.run(10s + late * 90ms);
        s.tips[0].plugged = false;
        s.run(1s);
        check(s.tool.fault() == TipFault::jumping, "Er10");
        s.tips[0].plugged = true;
        s.run(2900ms);
        s.secondTool      = true;
        auto const before = s.heated;
        s.run(10s);
        check(s.heated == before && s.tool.fault() == TipFault::secondTool, "no heat");
    }

    testCase(
      "lost peaks: no arm is read through the other one's thermocouple, the look finds back");
    {
        Station s{};
        s.run(10s);
        s.tips[0].sensor = Sensor::stuck;
        s.tips[0].stuckC = 50.0;
        auto const b     = s.tool.side(Arm::b).last;
        s.noPeak         = [](std::uint32_t slot) { return slot == 0; };
        s.run(500ms);
        check(TipReading::distance(s.tool.side(Arm::b).last, b) < TipReading::degrees(60),
              "arm B keeps its own");
        Station t{};
        t.noPeak = [](std::uint32_t slot) { return slot == 5; };
        t.run(20s);
        check(t.tool.fault() == TipFault::none && std::abs(t.tips[0].tt - 20.0 - t.setpointC) < 12.0
                && std::abs(t.tips[1].tt - 20.0 - t.setpointC) < 12.0,
              "heats without that peak");
    }

    testCase("the half-waves the other way round: seen by the readings, before any heat");
    {
        Station s{};
        s.mislabelled = true;
        s.run(20s);
        check(s.wrongHalfWave == 0 && s.tool.wrongHalfWaves == 0, "seen before the first heat");
        check(s.tool.fault() == TipFault::none && std::abs(s.tips[0].tt - 20.0 - s.setpointC) < 12.0
                && std::abs(s.tips[1].tt - 20.0 - s.setpointC) < 12.0,
              "both heat up and hold");
        Station t{};
        t.run(20s);
        check(t.wrongHalfWave == 0 && t.tool.wrongHalfWaves == 0, "never when they are right");
    }

    testCase("the tip switch at rest: the arm's that is read next");
    {
        Station s{};
        for(int i = 0; i < 500; ++i) {
            s.halfCycle();
            check((s.tool.resting() == Arm::b) == (s.input == Tweezers::Input::armB), "its own");
            if(s.input == Tweezers::Input::armB) { check(s.tool.frame.slot == 0, "before heat"); }
        }
    }

    testCase("a tip pulled out of one arm: its open input is Er10 within a second, both arms off");
    for(std::size_t i = 0; i < 2; ++i) {
        Station s{};
        s.run(10s);
        s.tips[i].plugged = false;
        s.run(1500ms);
        check(s.tool.arms[i].guard.fault() == TipFault::jumping, "that arm's Er10");
        auto const before = s.heated;
        s.run(2s);
        check(s.heated == before, "nothing heats");
    }

    testCase("no tweezers in J9: a scan finds the tool in connector 1, nothing heats");
    {
        Station s{};
        s.secondTool      = true;
        s.tips[0].plugged = false;
        s.tips[1].plugged = false;
        s.run(6s);
        check(s.tool.others.socket(1) == Protocol::Socket::tool, "J11: a tool");
        check(s.tool.others.socket(2) == Protocol::Socket::empty, "J10: empty");
        check(s.tool.fault() == TipFault::jumping, "Er10, not Er11");
        check(s.heated[0] + s.heated[1] == 0, "no heat");
        s.secondTool = false;
        s.run(5s);
        check(s.tool.others.socket(1) == Protocol::Socket::empty, "gone");
    }

    testCase(
      "a handle without a tip in J9: as good as empty, the others are looked at; a tip pushed in "
      "is found");
    {
        Station s{};
        s.oneTip     = true;
        s.noTip      = true;
        s.secondTool = true;
        s.run(8s);
        check(s.tool.kind() == J9Tool::Kind::unknown && s.tool.emptyHandle(), "nothing to heat");
        check(s.tool.others.socket(1) == Protocol::Socket::tool, "J11: a tool");
        check(s.tool.others.socket(2) == Protocol::Socket::empty, "J10: empty");
        check(!s.tool.latched() && s.heated[0] + s.heated[1] == 0, "no heat, nothing latched");
        s.secondTool = false;
        s.noTip      = false;
        s.run(6s);
        check(s.tool.kind() == J9Tool::Kind::oneTip && !s.tool.emptyHandle(), "one tip now");
        check(s.heated[0] + s.heated[1] == 0, "not heated as tweezers");
    }

    testCase("in a scan no reading is an arm's, not even back on it before its input has settled");
    {
        Station s{};
        s.tips[0].plugged     = false;
        s.tips[1].plugged     = false;
        std::uint32_t scanned = 0;
        std::uint32_t taken   = 0;
        for(int i = 0; i != 1'000; ++i) {
            bool const before = s.tool.others.scanning();
            auto const at     = s.tool.arms[0].at;
            s.run(10ms);
            if(!before || !s.tool.others.scanning()) { continue; }
            ++scanned;
            taken += s.tool.arms[0].at != at ? 1U : 0U;
        }
        check(scanned > 300 && taken == 0, "none taken");
    }

    testCase("the trace: a frame's conversions, the slots each arm was heated in");
    {
        Station s{};
        s.run(3s);
        auto const& t = s.tool.lastFrame();
        check((t.heatedA & t.heatedB) == 0, "one arm a slot");
        check(((t.heatedA | t.heatedB) & 0x7C1) == 0, "none in slots 0 and 6 to 10");
        auto const number = t.number;
        s.run(110ms);
        check(s.tool.lastFrame().number == static_cast<std::uint8_t>(number + 1), "one a frame");
        for(std::size_t const slot : {0U, 1U, 7U, 8U, 9U, 10U}) {   // under heat it is anything
            check(s.tool.lastFrame().raw[slot] != 0, "read");
        }
    }

    testCase("a cold tip reads cold, the lower half-wave on the floor or not");
    for(double const c : {20.0, 40.0, 60.0, 80.0, 100.0, 120.0}) {
        Station s{};
        s.allowed = false;
        for(auto& t : s.tips) {
            t.th = t.tt = t.ts = c;
            t.cT               = 1e6;   // it stays there
        }
        s.run(2s);
        for(auto const& side : s.tool.arms) {
            double const read = side.reading.numerical_value_in(TipReading::Centi::unit) / 100.0;
            std::printf("  %.0f C: %.1f\n", c - 20.0, read);
            check(std::abs(read - std::max(c - 20.0, floorC)) < 3.0, "as it is");
        }
    }

    testCase("tweezers or one tip: told before any heat, cold and hot");
    for(double const c : {5.0, 20.0, 100.0, 200.0, 330.0, 470.0}) {
        for(int which = 0; which != 4; ++which) {
            Station s{};
            s.oneTip      = which >= 2;
            s.pin4Open    = which == 3;
            s.mislabelled = which == 1;
            for(auto& t : s.tips) { t.th = t.tt = t.ts = c; }
            double at = -1.0;
            while(s.seconds() < 3.0 && at < 0.0) {
                bool const known = s.tool.kind() != J9Tool::Kind::unknown;
                if(known) { at = s.seconds(); }
                check(known || s.heated[0] + s.heated[1] == 0, "no heat before");
                s.halfCycle();
            }
            auto const kind = s.tool.kind();
            check(at > 0.3 && at < 0.8, "known in 0.8 s, not from the first frames");
            check(kind == (s.oneTip ? J9Tool::Kind::oneTip : J9Tool::Kind::tweezers), "and right");
            if(s.oneTip) {
                s.run(20s);
                check(s.heated[0] + s.heated[1] == 0, "one tip is never heated as tweezers");
            }
        }
    }

    testCase("tweezers really over 600 C: Er4, although they read only 300");
    {
        Station s{};
        s.run(3s);
        check(s.tool.kind() == J9Tool::Kind::tweezers && s.tool.fault() == TipFault::none, "known");
        for(auto& t : s.tips) {
            t.th = t.tt = t.ts = 340.0;
            t.cT               = 1e6;
        }
        s.run(2s);
        check(s.tool.fault() == TipFault::overRange, "held");
    }

    testCase("a C120's real temperature, as measured with a sensor on the tip");
    {
        using TipReading::degrees;
        using Tweezers::Scale;
        for(auto const& [read, real] :
            {
              std::pair{107, 212},
              {158, 317},
              {184, 370}
        })
        {
            check(TipReading::distance(Scale::real(degrees(read)), degrees(real)) <= degrees(3),
                  "real");
        }
        // the runs with the worse contact: never hotter than the scale says
        for(auto const& [read, real] :
            {
              std::pair{100, 194},
              {120, 232},
              {130, 239},
              {150, 278},
              {160, 300},
              {190, 360}
        })
        {
            auto const more = Scale::real(degrees(read)) - degrees(real);
            check(more >= degrees(0) && more <= degrees(24), "a contact only loses");
        }
        for(int t = 100; t <= 450; t += 10) {
            check(TipReading::distance(Scale::real(Scale::read(degrees(t))), degrees(t))
                    < TipReading::centi(5),
                  "there and back");
        }
        check(Scale::read(degrees(300)) < degrees(160), "300 °C is asked for as less than 160");
    }

    testCase("one tip found in J9 while Er10 still holds: asked again only once the input opens");
    {
        // the station's guard goes through every change of the selection (Temp::setChannel); recorded 2026-12-29: a C245 pulled
        // from channel 2 and plugged into 3 was found and asked again twice a second, never heated
        Guard                         g{};
        J9Watch<SimClock::time_point> watch{};
        SimClock::time_point          now{};
        bool                          removed = false;   // the changer's signal
        auto const                    read    = [&](int raw) {
            now += 50ms;
            auto const c = TipReading::temperature(static_cast<std::uint16_t>(raw), calibration);
            static_cast<void>(g.conversion(now,
                                           static_cast<std::uint16_t>(raw),
                                           c,
                                           c,
                                           TipReading::degrees(300),
                                           removed));
            return watch.askAgain(now,
                                  SecondTool::heatedOf(g) == SecondTool::Heated::open,
                                  removed);
        };
        auto const pull = [&](int times) {
            bool asked = false;
            for(int i = 0; i != times; ++i) { asked = read(i % 2 == 0 ? 65'520 : 1'700) || asked; }
            return asked;
        };
        auto const select = [&] {
            g.cartridge(Cartridge::Type::unknown);
            watch.selected(now);
        };
        static_cast<void>(pull(20));
        check(g.fault() == TipFault::jumping, "Er10 from the pull");
        select();
        bool asked = false;
        for(int i = 0; i != 30; ++i) { asked = read(1'310) || asked; }
        check(!asked && g.fault() == TipFault::jumping, "held, not asked");
        for(int i = 0; i != 40; ++i) { asked = read(1'310) || asked; }
        check(!asked && g.fault() == TipFault::none, "the hold ends by itself");
        check(pull(10), "pulled: asked at once");
        select();
        check(!pull(6), "open from the start: a moment to settle");
        check(pull(6), "then asked: what comes next may be tweezers");

        // at the changer (dominic, 2026-12-29: "it thinks it is a pinzette"): the tip comes out, the handle stays plugged in
        select();
        asked = false;
        for(int i = 0; i != 100; ++i) { asked = read(i % 2 == 0 ? 1'310 : 1'320) || asked; }
        removed = true;
        for(int i = 0; i != 20; ++i) { asked = read(i % 2 == 0 ? 1'310 : 1'320) || asked; }
        check(!pull(40) && !asked, "the tip out at the changer: the same tool, not asked");
        for(int i = 0; i != 100; ++i) { asked = read(i % 2 == 0 ? 1'310 : 1'320) || asked; }
        removed = false;
        for(int i = 0; i != 100; ++i) { asked = read(i % 2 == 0 ? 1'310 : 1'320) || asked; }
        check(!asked, "the next tip in and off the changer: heated on without a question");
        check(g.fault() == TipFault::none, "and nothing holds or latched");
        removed = true;
        check(!pull(10), "the tip out again");
        removed = false;
        check(pull(20), "away from the changer without a tip, or unplugged: asked");
        // the contact opens before the changer's signal comes: Er10 is there already
        select();
        check(!pull(6) && g.fault() == TipFault::jumping, "open");
        removed = true;
        check(!pull(40), "at the changer: still not asked");
        removed = false;
        check(pull(2), "off it and still open: asked");
    }

    testCase("the rule on what the station recorded (raw counts, positive and negative half-wave)");
    {
        struct Seen {
            std::array<int, 2> a;
            std::array<int, 2> b;
            J9Tool::Kind       kind;
        };

        auto const c = [](int raw) {
            return TipReading::temperature(static_cast<std::uint16_t>(raw), calibration);
        };
        using enum J9Tool::Kind;
        for(
          auto const& s :
          {
            Seen{  {5'990, 1'222},   {6'660, 1'222}, tweezers},
            Seen{  {1'222, 5'990},   {1'222, 6'660}, tweezers},
            Seen{  {5'990, 1'222},   {1'222, 6'660},  unknown},
            Seen{  {1'331, 2'439},   {1'656, 1'625},   oneTip},
            Seen{  {1'337, 2'568},  {65'520, 1'781},   oneTip},
            // hot, straight from another connector (2026-12-29: never told, the station stayed cold)
            Seen{{27'234, 31'504},     {998, 1'769},   oneTip},
            Seen{ {9'858, 14'207},     {988, 1'767},   oneTip},
            Seen{ {5'999, 10'402},     {992, 1'771},   oneTip},
            Seen{ {65'520, 1'658},  {65'520, 1'778},  unknown},
            Seen{{65'520, 65'520},   {1'322, 1'500},  unknown},
            Seen{{65'520, 65'520},   {6'660, 1'222},  unknown},
            Seen{{65'520, 65'520}, {65'520, 65'520},  unknown},
            Seen{  {2'000, 2'100},   {6'660, 1'222},  unknown}
        })
        {
            check(J9Tool::judge({c(s.a[1]), c(s.a[0])}, {c(s.b[1]), c(s.b[0])}) == s.kind,
                  "judged");
        }
    }

    testCase("not tweezers for certain: no heat");
    for(int which = 0; which != 4; ++which) {
        Station s{};
        if(which == 0) { s.tips[0].plugged = false; }
        if(which == 1) { s.tips[1].plugged = false; }
        if(which >= 2) {
            auto& t  = s.tips[which == 2 ? 0 : 1];
            t.sensor = Sensor::stuck;
            t.stuckC = 40.0;
        }
        s.run(30s);
        check(s.heated[0] + s.heated[1] == 0, "one arm empty or dead from the start");
        check(s.tool.kind() != J9Tool::Kind::tweezers, "not taken for tweezers");
        check(!s.tool.latched(), "and nothing latched");
    }

    testCase("tweezers pulled, one tip in their place: asked again, never heated");
    for(int late = 0; late != 30; ++late) {
        Station s{};
        s.run(10s + late * 37ms);
        for(auto& t : s.tips) { t.plugged = false; }
        s.run(1s);
        check(s.tool.kind() == J9Tool::Kind::unknown, "forgotten");
        auto const before = s.heated;
        for(auto& t : s.tips) { t = Tip{}; }
        s.oneTip = true;
        s.run(20s);
        check(s.tool.kind() == J9Tool::Kind::oneTip && s.heated == before, "one tip, no heat");
    }

    testCase("an hour of holding: no fault out of noise");
    {
        Station s{};
        s.run(1h);
        print("1 h", s, {});
        check(s.sawFault == TipFault::none && s.wrongHalfWave == 0, "none");
    }
    return Test::finish();
}
