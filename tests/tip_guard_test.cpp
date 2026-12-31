// src/TipGuard.hpp driven in a closed loop: a tip (first-order thermal model), its heater current, the firmware's
// cadence (a tip conversion at every zero crossing, a PID update every 10, a current conversion at every peak,
// Temp::adcCallback's on-cycle count) and the guard. Simulated time only - no clock is read.
//
// The plant: the thermocouple reads the tip minus the cold junction (the firmware has no cold-junction compensation),
// T' = rate * heating - (T - ambient) / tau: 120 °C/s at a 12.2 A peak, a C245 recorded on the station (2026-12-29; one node,
// no lag - tests/heater_control_test.cpp has the fitted plant). The current: ACS725LLCTR-20AB, 66 mV/A around VCC/2, read against the
// 2.5 V reference, one sign per half-cycle (AC), clipped by the ADC at 2.5 V.
#include "Check.hpp"
#include "HeaterLoop.hpp"
#include "TipGuard.hpp"
#include "TipReading.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <initializer_list>

namespace {

struct SimClock {
    using duration   = std::chrono::microseconds;
    using rep        = duration::rep;
    using period     = duration::period;
    using time_point = std::chrono::time_point<SimClock>;
};

using Guard = TipGuard<SimClock::time_point>;

constexpr float adcToTempFactor
  = 0.01115F;   // the plant's side: what a count means (TipReading::temperature)
constexpr float rawFullScale = 65520.0F;   // 16 x 4095 (DS40001882L Table 33-2)
constexpr float rawPerVolt   = rawFullScale / 2.5F;
constexpr float rawPerAmp    = static_cast<float>(
  safetyConfig::currentRawPerAmp.numerical_value_in(mp_units::one / mp_units::si::ampere));

struct Tip {
    float riseCPerS{120.0F};   // full power, no losses
    float tauS{15.0F};         // the losses' time constant in air
    float peakA{12.2F};        // the heater current at the peak, cold (20 °C)
    float ptcPerK{0.00006F};   // current and heat fall as 1 / (1 + ptc (T - 20)): -2 % at 330 °C
    float ambientC{20.0F};
    float tipC{20.0F};
    float loadPerS{0.0F};   // a joint: extra loss per °C over ambient (1/s)

    /// The peak current now: the heater at the tip's temperature (one node); the heat follows it (P = V I).
    [[nodiscard]] float ptc() const { return 1.0F / (1.0F + ptcPerK * (tipC - 20.0F)); }

    [[nodiscard]] float amps() const { return peakA * ptc(); }

    void step(bool  heating,
              float dtS) {
        float const losses = (tipC - ambientC) * (1.0F / tauS + loadPerS);
        tipC += ((heating ? riseCPerS * ptc() : 0.0F) - losses) * dtS;
    }
};

/// What the sensor chain gives the ADC for a tip temperature; the healthy one with the ADC's noise.
enum class Sensor : std::uint8_t {
    healthy,
    deadAtZero,   // stuck at the bottom rail, no noise (a shorted input, a dead amplifier)
    open,   // the thermocouple open: the 1 MOhm pull-downs, the amplifier near 0 V with some noise
    topRail,   // the front end driven high
    frozen,
    readsLow,
    sinking,
    attenuated,
    floating,   // a cartridge out of the handle: TC+ on the floating heater winding (through Tip1Sw), the conversions
    // alternate with the mains polarity - measured on the station 2026-11-06: raw ~55520 / ~10075
};

constexpr float floatingHighRaw = 55520.0F;   // 619 °C
constexpr float floatingLowRaw  = 10075.0F;   // 112 °C

struct Station {
    Tip           tip{};
    Guard         guard{};
    Sensor        sensor{Sensor::healthy};
    float         setpointC{350.0F};
    bool          inhibited{false};    // the transformer limit
    bool          tipRemoved{false};   // the remove signal
    bool          heaterPresent{true};
    float         attenuation{3.0F};
    std::uint16_t frozenRaw{};
    float         lowC{10.0F};   // Sensor::readsLow, and where Sensor::sinking ends
    float         sinkingC{};
    float         sinkStepC{};
    std::uint8_t
          second{};   // a second tool in this connector (2 or 3), 0: none; the station heats 1
    float secondC{25.0F};
    float currentZeroV{1.65F + 0.02F};   // VCC/2 and some offset
    // the heat switch shorted until the safe state: both MOSFETs of its pair (current in every half-cycle), or one
    // (the other's body diode carries one mains polarity only)
    enum class Stuck : std::uint8_t { no, both, positiveOnly, negativeOnly };
    Stuck stuck{Stuck::no};
    bool  safeState{false};   // Temp::switchOff on a latched fault: the second switch (Tip1Sw) open
    int edgeSamples{0};   // unheated samples right after heat that still read the heater's current
    int spikeEvery{0};    // an isolated noCurrent x 10 spike on every n-th unheated sample
    int currentNoise{60};   // +- LSB of the sum (27 mA RMS is ~50)
    int floatingLeft{
      0};   // the next n tip conversions read Sensor::floating, then the sensor again
    int                       edgeLeft{};
    int                       unheatedCount{};
    int                       unheatedSinceStuck{};
    std::uint32_t             noise{12345};
    std::chrono::microseconds halfCycle{10'000};   // 50 Hz

    SimClock::time_point             now{};
    HeaterLoop<SimClock::time_point> loop{};   // Temp::adcCallback's PID, delivery and guard feeds
    TipReading::Centi                reading{};    // Temp::lastTempVal: the two-sample mean
    float                            readingC{};   // the same in °C, for the checks
    bool                             positive{true};
    std::uint32_t                    heated{};   // half-cycles with heat in the tip
    std::uint32_t        switchedOn{};           // half-cycles the guard let the heat switch close
    std::uint32_t        heatedWhileHeld{};      // ... while the guard held or latched
    std::uint32_t        halfCycles{};
    SimClock::time_point faultAt{};
    TipFault             lastFault{TipFault::none};
    bool                 sawFault{false};   // any fault at any time, also one that cleared again
    float                tipAtFault{};

    int dither(int span) {
        noise = noise * 1'664'525U + 1'013'904'223U;
        return static_cast<int>((noise >> 16U) % static_cast<std::uint32_t>(2 * span + 1)) - span;
    }

    std::uint16_t raw() {
        // +-10 LSB of the 16-sample sum, about the ADC's own noise (TimingConfig.hpp stuckMaxSpanRaw)
        auto const d = static_cast<float>(dither(10));
        float      lsb{};
        if(auto const reads = loop.reads(); reads != 1) {
            // with nothing in the heated connector the others read open whatever is in them
            return reads == second && heaterPresent
                   ? static_cast<std::uint16_t>(secondC / adcToTempFactor + d)
                   : HeaterLoop<SimClock::time_point>::emptyRaw(positive);
        }
        if(floatingLeft > 0) {
            auto next = loop.frame;
            next.crossing();
            if(next.clear()) { --floatingLeft; }   // only the readings the guard takes are counted
            return static_cast<std::uint16_t>((positive ? floatingHighRaw : floatingLowRaw) + d);
        }
        switch(sensor) {
        case Sensor::healthy:    lsb = (tip.tipC - tip.ambientC) / adcToTempFactor + d; break;
        case Sensor::deadAtZero: lsb = 0.0F; break;
        case Sensor::open:       lsb = 40.0F + d; break;
        case Sensor::topRail:    lsb = rawFullScale; break;
        case Sensor::frozen:     return frozenRaw;
        case Sensor::readsLow:   lsb = lowC / adcToTempFactor + d; break;
        case Sensor::sinking:
            sinkingC = std::max(lowC, sinkingC - sinkStepC);
            lsb      = sinkingC / adcToTempFactor + d;
            break;
        case Sensor::attenuated:
            lsb = (tip.tipC - tip.ambientC) / attenuation / adcToTempFactor + d;
            break;
        case Sensor::floating: lsb = (positive ? floatingHighRaw : floatingLowRaw) + d; break;
        }
        return static_cast<std::uint16_t>(std::clamp(lsb, 0.0F, rawFullScale));
    }

    std::uint16_t currentRaw(float amps) {
        float const v = currentZeroV * rawPerVolt + (positive ? amps : -amps) * rawPerAmp
                      + static_cast<float>(dither(currentNoise));
        return static_cast<std::uint16_t>(std::clamp(v, 0.0F, rawFullScale));
    }

    /// A feed said "off now": Temp::tripOff - with a latched fault switchOff() runs the safe state.
    void off() {
        if(guard.latched()) { safeState = true; }
    }

    /// One half-cycle, in Temp::adcCallback's order: the tip at the crossing, the current at the peak.
    void halfCycleStep() {
        bool const          heldBefore = guard.fault() != TipFault::none;
        std::uint16_t const r          = raw();
        // the firmware's decision (tests/HeaterLoop.hpp: Temp::adcCallback's order and code)
        bool heating = loop.tipConversion(
          guard,
          now,
          r,
          TipReading::degrees(static_cast<std::int32_t>(std::lround(setpointC))),
          positive,
          inhibited,
          tipRemoved);
        if(loop.tripped) { off(); }   // Temp::tripOff
        reading = loop.reading;
        readingC
          = static_cast<float>(TipReading::count(reading)) / 100.0F;   // the plant's side: float °C
        if(heating) { ++switchedOn; }

        bool const leaks    = !safeState
                           && (stuck == Stuck::both || (stuck == Stuck::positiveOnly && positive)
                               || (stuck == Stuck::negativeOnly && !positive));
        bool const conducts = (heating || leaks) && heaterPresent;
        float      amps     = conducts ? tip.amps() : 0.0F;
        if(!heating) {
            ++unheatedCount;
            if(stuck != Stuck::no) { ++unheatedSinceStuck; }
            if(edgeLeft > 0) {   // worst case: the sample still sees the half-cycle that just ended
                --edgeLeft;
                amps = tip.amps();
            } else if(spikeEvery > 0 && unheatedCount % spikeEvery == 0) {
                amps = static_cast<float>(
                         safetyConfig::noCurrent.numerical_value_in(mp_units::si::ampere))
                     * 10.0F;
            }
        } else {
            edgeLeft = edgeSamples;
        }
        auto const atPeak = now + halfCycle / 2;
        if(guard.currentSample(atPeak, currentRaw(amps), heating, positive)) {
            heating            = false;
            loop.frame.looking = false;   // Temp::endLook
            off();
        }
        loop.atPeak();

        bool const heats = conducts && (heating || leaks);
        ++halfCycles;
        if(heats) { ++heated; }
        if(heats && heldBefore) { ++heatedWhileHeld; }
        if(guard.fault() != lastFault) {
            lastFault  = guard.fault();
            sawFault   = true;
            faultAt    = now;
            tipAtFault = tip.tipC;
        }

        constexpr int substeps = 10;
        float const   dtS      = std::chrono::duration<float>(halfCycle).count() / substeps;
        for(int i = 0; i < substeps; ++i) { tip.step(heats, dtS); }
        positive = !positive;
        now += halfCycle;
    }

    template<typename Rep,
             typename Period>
    void run(std::chrono::duration<Rep,
                                   Period> d) {
        auto const end = now + std::chrono::duration_cast<SimClock::duration>(d);
        while(now < end) { halfCycleStep(); }
    }

    /// Run until `until` holds or `limit` passed; false: the limit.
    template<typename Rep,
             typename Period>
    bool runUntil(std::chrono::duration<Rep,
                                        Period>              limit,
                  std::function<bool(Station const&)> const& until) {
        auto const end = now + std::chrono::duration_cast<SimClock::duration>(limit);
        while(now < end) {
            if(until(*this)) { return true; }
            halfCycleStep();
        }
        return until(*this);
    }

    bool runUntilFault(std::chrono::milliseconds limit) {
        return runUntil(limit,
                        [](Station const& st) { return st.guard.fault() != TipFault::none; });
    }

    [[nodiscard]] double secondsSince(SimClock::time_point t) const {
        return std::chrono::duration<double>(faultAt - t).count();
    }
};

using namespace std::chrono_literals;

/// From cold out of full power and held there `hold` long, untouched (the firmware's PID: it settles at the setpoint;
/// the PD before 2026-11-07 settled ~17 °C below it for this model's big cartridge at 450 °C).
bool healthyRun(Station&             s,
                std::chrono::seconds hold) {
    bool const reached
      = s.runUntil(60s, [](Station const& st) { return st.readingC >= st.setpointC - 30.0F; });
    s.run(hold);
    return reached;
}

char const* name(TipFault f) {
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

void healthyCases() {
    Test::testCase("healthy heat-up from cold, then holding 350 °C: no fault");
    {
        Station s{};
        Test::check(healthyRun(s, 60s), "reaches the setpoint");
        Test::check(s.guard.fault() == TipFault::none, "no fault");
        Test::check(std::fabs(s.readingC - 350.0F) < 15.0F, "regulates near 350");
    }

    Test::testCase("nothing heats before the current sensor's zero is measured");
    {
        Station s{};
        for(std::uint32_t i = 0; i < safetyConfig::currentZeroSamples; ++i) { s.halfCycleStep(); }
        Test::check(s.heated == 0, "the first half-cycles stay cold");
        s.run(200ms);
        Test::check(s.heated > 0, "then it heats");
    }

    Test::testCase("healthy heat-up at 60 Hz: no fault");
    {
        Station s{};
        s.halfCycle = std::chrono::microseconds{8'333};
        Test::check(healthyRun(s, 30s), "reaches the setpoint");
        Test::check(s.guard.fault() == TipFault::none, "no fault");
    }

    Test::testCase("a cartridge twice as heavy, to 450 °C: no fault");
    {
        Station s{};
        s.tip.riseCPerS = 120.0F / 2.0F;
        s.tip.tauS      = 60.0F;
        s.setpointC     = 450.0F;
        Test::check(healthyRun(s, 30s), "reaches the setpoint");
        Test::check(s.guard.fault() == TipFault::none, name(s.guard.fault()));
    }

    Test::testCase("a cartridge with two thirds of the power and the current, to 450 °C: no fault");
    {
        Station s{};
        s.tip.riseCPerS = 120.0F / 1.5F;
        s.tip.peakA     = 12.2F / 1.5F;
        s.tip.tauS      = 30.0F;
        s.setpointC     = 450.0F;
        Test::check(healthyRun(s, 30s), "reaches the setpoint");
        Test::check(s.guard.fault() == TipFault::none, name(s.guard.fault()));
    }

    Test::testCase("a 48 V transformer (twice the rise per amp): no fault");
    {
        Station s{};
        s.tip.riseCPerS = 240.0F;
        Test::check(healthyRun(s, 10s), "reaches the setpoint");
        Test::check(s.guard.fault() == TipFault::none, name(s.guard.fault()));
    }

    Test::testCase("cold tip put into a joint at once: neither Er1, Er3 nor Er6");
    {
        Station s{};
        s.tip.loadPerS = 0.4F;   // full power equilibrium ~ 20 + 103 / 0.47 = 240 °C
        s.run(10s);
        auto const f = s.guard.fault();
        Test::check(f != TipFault::noRise && f != TipFault::stuck && f != TipFault::tooLittleRise,
                    name(f));
    }

    Test::testCase("hot tip held in a big joint at full power for 10 s: no fault");
    {
        Station s{};
        Test::check(healthyRun(s, 5s), "reaches the setpoint");
        s.tip.loadPerS = 0.35F;   // full power plateau ~ 20 + 103 / 0.42 = 265 °C
        s.run(10s);
        Test::check(s.readingC < 320.0F, "the joint pulled it down (full power)");
        s.tip.loadPerS = 0.0F;
        s.run(10s);
        Test::check(s.guard.fault() == TipFault::none, name(s.guard.fault()));
    }

    Test::testCase("transformer limit holds the heater off at full demand: no fault");
    {
        Station s{};
        s.inhibited = true;
        s.run(40s);
        Test::check(s.guard.fault() == TipFault::none,
                    "a heater held off is not a tip that does not warm");
        s.inhibited = false;
        Test::check(healthyRun(s, 5s), "heats once free");
        Test::check(s.guard.fault() == TipFault::none, "no fault");
    }

    Test::testCase("a single over-range conversion: no fault");
    {
        Station s{};
        Test::check(healthyRun(s, 2s), "reaches the setpoint");
        s.sensor = Sensor::topRail;
        s.halfCycleStep();
        s.halfCycleStep();   // the two-sample mean carries one more
        s.sensor = Sensor::healthy;
        s.run(5s);
        Test::check(!s.sawFault, "no fault, not even one that cleared");
    }

    Test::testCase(
      "regulating for 60 s, two worst-case edge samples after every heated half-cycle: no Er9");
    {
        Station s{};
        s.edgeSamples
          = 2;   // two samples in a row after every heated half-cycle still read full current
        Test::check(healthyRun(s, 60s), "reaches the setpoint");
        Test::check(!s.sawFault, name(s.lastFault));
        Test::check(s.guard.currentWhileOff() > 0, "the disturbances were seen, and counted only");
    }

    Test::testCase(
      "regulating for 60 s, one edge sample, isolated spikes, 4 x the sensor noise: no Er9");
    {
        Station s{};
        s.edgeSamples  = 1;
        s.spikeEvery   = 7;     // an isolated 5 A spike on every 7th unheated sample
        s.currentNoise = 200;   // ~115 mA, 4 x the ACS725's 27 mA RMS
        Test::check(healthyRun(s, 60s), "reaches the setpoint");
        Test::check(!s.sawFault, name(s.lastFault));
    }

    Test::testCase("a 5 A spike in the boot zero measurement: the median ignores it, no Er9");
    {
        Station s{};
        s.spikeEvery
          = 4;   // the 4th and 8th of the 8 zero samples: one in the middle of the unsorted order
        s.run(200ms);
        s.spikeEvery = 0;
        Test::check(healthyRun(s, 10s), "reaches the setpoint");
        Test::check(!s.sawFault, name(s.lastFault));
    }

    Test::testCase("boot zero measured off nominal (1.80 V, inside the window): no Er8, no Er9");
    {
        Station s{};
        s.currentZeroV = 1.80F;
        Test::check(healthyRun(s, 10s), "reaches the setpoint");
        Test::check(!s.sawFault, name(s.lastFault));
    }
}

void latchedCases() {
    Test::testCase(
      "dead sensor at the zero rail: Er3 or Er1 within 5 s (the pause included), latched, heater "
      "off");
    {
        Station s{};
        s.sensor = Sensor::deadAtZero;
        Test::check(s.runUntilFault(8s), "tripped");
        Test::check(s.guard.fault() == TipFault::stuck || s.guard.fault() == TipFault::noRise,
                    name(s.guard.fault()));
        Test::check(s.secondsSince({}) <= 5.0, "the fast window and two sensor tests");
        Test::check(s.tipAtFault < 250.0F, "the tip did not overheat");
        std::printf("  dead at zero: %s after %.2f s, tip %.0f °C\n",
                    name(s.guard.fault()),
                    s.secondsSince({}),
                    static_cast<double>(s.tipAtFault));
        s.run(30s);
        Test::check(s.guard.latched(), "latched");
        Test::check(s.heatedWhileHeld == 0, "no half-cycle heated after the trip");
    }

    Test::testCase("sensor reading low (10 °C, live noise): Er1 within 5 s");
    {
        Station s{};
        s.sensor = Sensor::readsLow;
        Test::check(s.runUntilFault(8s), "tripped");
        Test::check(s.guard.fault() == TipFault::noRise, name(s.guard.fault()));
        Test::check(s.secondsSince({}) <= 5.0, "the fast window and two sensor tests");
        s.run(10s);
        Test::check(s.heatedWhileHeld == 0, "heater off after the trip");
    }

    Test::testCase("sensor fails low in use (hot tip): Er1 within 5 s, under 3 s of it heated");
    {
        Station s{};
        Test::check(healthyRun(s, 5s), "reaches the setpoint");
        s.sensor         = Sensor::readsLow;
        auto const since = s.now;
        Test::check(s.runUntilFault(8s), "tripped");
        Test::check(s.guard.fault() == TipFault::noRise || s.guard.fault() == TipFault::slowRise,
                    name(s.guard.fault()));
        Test::check(s.secondsSince(since) <= 5.0, "within 5 s");
    }

    Test::testCase("reading sinks to 10 °C over 0.4 s in use (a failing contact): Er1 within 6 s");
    {
        Station s{};
        Test::check(healthyRun(s, 5s), "reaches the setpoint");
        s.sensor         = Sensor::sinking;
        s.sinkingC       = s.readingC;
        s.sinkStepC      = s.readingC / 40.0F;   // 40 conversions
        auto const since = s.now;
        Test::check(s.runUntilFault(8s), "tripped");
        Test::check(s.guard.fault() == TipFault::noRise
                      || s.guard.fault() == TipFault::tooLittleRise
                      || s.guard.fault() == TipFault::slowRise,
                    name(s.guard.fault()));
        Test::check(s.secondsSince(since) <= 6.0, "within 6 s");
        std::printf("  sinking: %s %.2f s after the fault began, tip %.0f °C\n",
                    name(s.guard.fault()),
                    s.secondsSince(since),
                    static_cast<double>(s.tipAtFault));
    }

    Test::testCase("reading sinks to 100 °C over 0.4 s in use (above Er6's 50 °C): Er1 within 6 s");
    {
        Station s{};
        Test::check(healthyRun(s, 5s), "reaches the setpoint");
        s.sensor         = Sensor::sinking;
        s.lowC           = 100.0F;
        s.sinkingC       = s.readingC;
        s.sinkStepC      = s.readingC / 40.0F;
        auto const since = s.now;
        Test::check(s.runUntilFault(8s), "tripped");
        Test::check(s.guard.fault() == TipFault::noRise || s.guard.fault() == TipFault::slowRise,
                    name(s.guard.fault()));
        Test::check(s.secondsSince(since) <= 6.0, "within 6 s");
    }

    Test::testCase("reading frozen just below the setpoint in use: Er3 within 1.5 s");
    {
        Station s{};
        Test::check(healthyRun(s, 5s), "reaches the setpoint");
        s.sensor         = Sensor::frozen;
        s.frozenRaw      = static_cast<std::uint16_t>(330.0F / adcToTempFactor);
        auto const since = s.now;
        Test::check(s.runUntilFault(8s), "tripped");
        Test::check(s.guard.fault() == TipFault::stuck || s.guard.fault() == TipFault::slowRise,
                    name(s.guard.fault()));
        Test::check(s.secondsSince(since) <= 1.5, "within three stuck windows");
        s.run(10s);
        Test::check(s.heatedWhileHeld == 0, "heater off after the trip");
    }

    Test::testCase("front end with a third of the gain: Er6 within 3.5 s, before the tip burns");
    {
        Station s{};
        s.sensor = Sensor::attenuated;
        Test::check(s.runUntilFault(8s), "tripped");
        Test::check(s.guard.fault() == TipFault::tooLittleRise, name(s.guard.fault()));
        Test::check(s.secondsSince({}) <= 3.5, "within 3.5 s");
        Test::check(s.tipAtFault < 350.0F, "the tip below 350 °C");
        std::printf("  attenuated x3: %s after %.2f s, tip %.0f °C\n",
                    name(s.guard.fault()),
                    s.secondsSince({}),
                    static_cast<double>(s.tipAtFault));
        s.run(10s);
        Test::check(s.heatedWhileHeld == 0, "heater off after the trip");
    }

    Test::testCase("the limit: half the gain looks like a cartridge twice as heavy - not caught");
    {
        Station s{};
        s.sensor      = Sensor::attenuated;
        s.attenuation = 2.0F;
        s.run(20s);
        Test::check(s.guard.fault() == TipFault::none, name(s.guard.fault()));
        std::printf("  attenuated x2: not caught, the real tip at %.0f °C for a 350 °C reading\n",
                    static_cast<double>(s.tip.tipC));
    }

    Test::testCase(
      "the limit: a cartridge three times as heavy looks like a third of the gain - Er6");
    {
        Station s{};
        s.tip.riseCPerS = 120.0F / 3.2F;
        s.tip.tauS      = 45.0F;
        s.runUntilFault(5s);
        Test::check(s.guard.fault() == TipFault::tooLittleRise, name(s.guard.fault()));
    }

    Test::testCase("current sensor zero outside 1.47 .. 1.83 V: Er8 at boot, never heats");
    {
        Station s{};
        s.currentZeroV = 0.3F;   // the sensor's output at its low rail
        s.run(5s);
        Test::check(s.guard.fault() == TipFault::currentSense, name(s.guard.fault()));
        Test::check(s.heated == 0, "nothing heated");
    }

    Test::testCase(
      "heat switch shorted in use: Er9 at the 3rd unheated half-cycle, safe state, then no "
      "current");
    {
        Station s{};
        Test::check(healthyRun(s, 5s), "reaches the setpoint");
        s.stuck            = Station::Stuck::both;
        auto const stuckAt = s.now;
        Test::check(s.runUntilFault(2s), "tripped");
        Test::check(s.guard.fault() == TipFault::stuckOn, name(s.guard.fault()));
        // the spread delivery (since 2026-11-07) heats between the unheated half-cycles: Er9 waits for
        // currentWhileOffHalfCycles of them in a row - at once below ~25 % duty, else once the switch's own heat has
        // driven the PID down (this tip regulates at ~40 %)
        Test::check(s.secondsSince(stuckAt) <= 1.5, "within 1.5 s");
        std::printf("  shorted switch: Er9 %.2f s after, %d unheated half-cycles\n",
                    s.secondsSince(stuckAt),
                    s.unheatedSinceStuck);
        Test::check(s.safeState, "the safe state ran");
        auto const heatedAt = s.heated;
        s.run(10s);
        Test::check(s.heated == heatedAt, "the second switch holds it off");
        Test::check(s.guard.latched(), "latched");
    }

    // one MOSFET of the switch's pair shorted (dominic, 2026-11-07: "the tip is always on as soon as I plug it in"):
    // the other's body diode carries one mains polarity, every other unheated half-cycle has no current - that ended
    // Er9's single run before it reached 2, and the tip heated at about half power for as long as it was in
    // (plans/jbc_stuck_switch)
    for(auto const which : {Station::Stuck::positiveOnly, Station::Stuck::negativeOnly}) {
        bool const plus = which == Station::Stuck::positiveOnly;
        Test::testCase(
          plus ? "one MOSFET of the heat switch shorted in use, + half-cycles: Er9, safe state"
               : "one MOSFET of the heat switch shorted in use, - half-cycles: Er9, safe state");
        Station s{};
        Test::check(healthyRun(s, 5s), "reaches the setpoint");
        s.stuck            = which;
        auto const stuckAt = s.now;
        Test::check(s.runUntilFault(10s), "tripped");
        Test::check(s.guard.fault() == TipFault::stuckOn, name(s.guard.fault()));
        std::printf("  one MOSFET shorted (%s): Er9 %.2f s after, tip %.0f °C at the trip\n",
                    plus ? "+" : "-",
                    s.secondsSince(stuckAt),
                    static_cast<double>(s.tipAtFault));
        Test::check(s.secondsSince(stuckAt) <= 3.0, "within 3 s");
        Test::check(s.tipAtFault <= s.setpointC + 30.0F, "the tip at most 30 °C over the setpoint");
        auto const why = s.guard.stuckSwitch();
        Test::check(why.positive == plus, "Er9 names the polarity");
        Test::check(plus ? why.current > Guard::MilliAmps{} : why.current < Guard::MilliAmps{},
                    "and the current's sign");
        Test::check((plus ? why.runNegative : why.runPositive) == 0,
                    "the other polarity carries nothing");
        Test::check(s.safeState, "the safe state ran");
        auto const heatedAt = s.heated;
        static_cast<void>(s.guard.takeOffCurrent());
        s.run(10s);
        Test::check(s.heated == heatedAt, "the second switch holds it off");
        // latched, the off current is still counted: the metrics show the second switch holding
        auto const [pos, neg] = s.guard.takeOffCurrent();
        Test::check(pos.samples > 400 && neg.samples > 400, "counted while latched");
        auto const away = [](Guard::MilliAmps x) { return x < Guard::MilliAmps{} ? -x : x; };
        Test::check(away(pos.extreme) < Guard::MilliAmps{200, Guard::milliAmps}
                      && away(neg.extreme) < Guard::MilliAmps{200, Guard::milliAmps},
                    "no current after the safe state");
    }

    Test::testCase(
      "one MOSFET of the heat switch shorted from the boot: the zero lands at half the current - "
      "Er8, safe state");
    {
        Station s{};
        s.setpointC = 0.0F;
        s.stuck     = Station::Stuck::positiveOnly;
        Test::check(s.runUntilFault(1s), "tripped");
        Test::check(s.guard.fault() == TipFault::currentSense, name(s.guard.fault()));
        Test::check(s.halfCycles == safetyConfig::currentZeroSamples, "at the zero");
        Test::check(s.safeState, "the safe state ran");
    }

    Test::testCase(
      "the off current per polarity: one MOSFET shorted shows in its polarity only, with its sign");
    {
        Station s{};
        s.setpointC = 0.0F;
        s.run(1s);   // the zero measured, nothing heated
        Test::check(s.guard.fault() == TipFault::none, name(s.guard.fault()));
        if(!s.positive) { s.halfCycleStep(); }
        static_cast<void>(s.guard.takeOffCurrent());
        s.stuck = Station::Stuck::positiveOnly;
        for(int i = 0; i < 4; ++i) { s.halfCycleStep(); }   // + - + -: the + run at 2, no trip yet
        Test::check(s.guard.fault() == TipFault::none, name(s.guard.fault()));
        auto const [pos, neg] = s.guard.takeOffCurrent();
        Test::check(pos.samples == 2 && neg.samples == 2, "two of each");
        auto const posMeanA
          = static_cast<float>(
              (pos.sum / std::int32_t{pos.samples}).numerical_value_in(Guard::milliAmps))
          / 1000.0F;
        auto const negMeanA
          = static_cast<float>(
              (neg.sum / std::int32_t{neg.samples}).numerical_value_in(Guard::milliAmps))
          / 1000.0F;
        std::printf("  off current: + %.2f A, - %.2f A (heater %.2f A)\n",
                    static_cast<double>(posMeanA),
                    static_cast<double>(negMeanA),
                    static_cast<double>(s.tip.amps()));
        Test::check(std::abs(posMeanA - s.tip.amps()) < 0.3F, "+: the heater's current, positive");
        Test::check(std::abs(negMeanA) < 0.2F, "-: none");
        Test::check(pos.extreme > Guard::MilliAmps{}, "the extreme keeps its sign");
    }

    Test::testCase(
      "heat switch shorted from the boot (standby, nothing asked for): Er9 right after the zero");
    {
        Station s{};
        s.setpointC = 0.0F;
        s.stuck     = Station::Stuck::both;
        Test::check(s.runUntilFault(1s), "tripped");
        Test::check(s.guard.fault() == TipFault::stuckOn, name(s.guard.fault()));
        Test::check(s.halfCycles
                      == safetyConfig::currentZeroSamples + safetyConfig::currentWhileOffHalfCycles,
                    "the zero, then the count");
        Test::check(s.safeState, "the safe state ran");
    }

    Test::testCase("heat switch shorted during Er7 (no tip): still Er9 when the tip is back");
    {
        Station s{};
        s.heaterPresent = false;
        s.run(1s);
        Test::check(s.guard.fault() == TipFault::noCurrent, name(s.guard.fault()));
        s.stuck         = Station::Stuck::both;
        s.heaterPresent = true;
        Test::check(s.runUntil(1s, [](Station const& st) { return st.guard.latched(); }),
                    "latched");
        Test::check(s.guard.fault() == TipFault::stuckOn, name(s.guard.fault()));
        Test::check(s.safeState, "the safe state ran");
    }

    Test::testCase(
      "a second tool in connector 2 or 3 from the start: Er11 before any heat, cold or hot");
    for(std::uint8_t const channel : {std::uint8_t{2}, std::uint8_t{3}}) {
        for(float const c : {25.0F, 200.0F, 450.0F}) {
            Station s{};
            s.second  = channel;
            s.secondC = c;
            Test::check(s.runUntilFault(1s), "held");
            Test::check(s.guard.fault() == TipFault::secondTool, name(s.guard.fault()));
            Test::check(s.loop.others.found().channel == channel, "the connector it is in");
            s.run(20s);
            Test::check(s.guard.fault() == TipFault::secondTool, "held while it is there");
            Test::check(s.heated == 0, "no half-cycle of heat");
            Test::check(!s.guard.latched(), "never a latch");

            s.second        = 0;
            auto const gone = s.now;
            Test::check(
              s.runUntil(5s, [](Station const& st) { return st.guard.fault() == TipFault::none; }),
              "unplugged: clears by itself");
            Test::check(s.now - gone >= 2900ms && s.now - gone <= 3200ms,
                        "3 s after it was unplugged");
            s.sawFault = false;
            Test::check(healthyRun(s, 10s), "then it heats up");
            Test::check(!s.sawFault, "without a fault");
        }
    }

    Test::testCase(
      "a second tool plugged in while the tip holds 350 °C or heats up: held within 2.5 s");
    for(auto const after : {300ms, 800ms, 5000ms, 7770ms, 9130ms}) {
        Station s{};
        s.run(after);
        Test::check(!s.sawFault, "no fault before");
        s.second         = 3;
        auto const since = s.now;
        Test::check(s.runUntilFault(3s), "held");
        Test::check(s.guard.fault() == TipFault::secondTool, name(s.guard.fault()));
        Test::check(s.secondsSince(since) <= 2.5, "one period of looks and two looks");
        auto const heated = s.heated;
        s.run(10s);
        Test::check(s.heated == heated, "no heat from then on");
    }

    Test::testCase("the heated tip pulled, the second tool stays: Er7 probes, back in: Er11 again");
    {
        Station s{};
        s.second = 2;
        s.run(1s);
        s.heaterPresent = false;
        s.sensor        = Sensor::floating;
        s.run(10s);
        Test::check(s.guard.fault() == TipFault::jumping || s.guard.fault() == TipFault::noCurrent,
                    name(s.guard.fault()));
        Test::check(s.heated == 0, "nothing heated");
        s.heaterPresent = true;
        s.sensor        = Sensor::healthy;
        Test::check(
          s.runUntil(5s,
                     [](Station const& st) { return st.guard.fault() == TipFault::secondTool; }),
          name(s.guard.fault()));
        Test::check(s.heated == 0, "seen before any heat");
    }

    Test::testCase("a latch holds: a healthy reading and current afterwards do not clear it");
    {
        Station s{};
        s.sensor = Sensor::deadAtZero;
        s.run(2s);
        auto const why = s.guard.fault();
        Test::check(latches(why), name(why));
        s.sensor = Sensor::healthy;
        s.run(60s);
        Test::check(s.guard.fault() == why, "same cause, still latched");
        Test::check(s.heatedWhileHeld == 0, "never heated again");
    }
}

void heldCases() {
    Test::testCase(
      "no current and a reading near 0 (an open thermocouple on the pull-downs): Er7, not latched, "
      "probes only");
    {
        Station s{};
        Test::check(healthyRun(s, 2s), "reaches the setpoint");
        s.sensor         = Sensor::open;
        s.heaterPresent  = false;
        auto const since = s.now;
        Test::check(s.runUntilFault(1s), "held");
        Test::check(s.guard.fault() == TipFault::noCurrent, name(s.guard.fault()));
        Test::check(s.secondsSince(since) <= 0.2, "within 50 ms of heating (and the PID's ramp)");
        std::printf("  pulled: %s after %.3f s\n", name(s.guard.fault()), s.secondsSince(since));
        auto const heatedBefore = s.heated;
        s.run(10s);
        Test::check(s.guard.fault() == TipFault::noCurrent, "still Er7, never a latch");
        Test::check(s.heated == heatedBefore, "no heat reached a tip (there is none)");

        Test::testCase("tip back: Er7 clears at the next probe, the heat-up is watched and passes");
        s.sensor        = Sensor::healthy;
        s.heaterPresent = true;
        s.tip.tipC      = s.tip.ambientC;   // a cold tip goes in
        auto const back = s.now;
        Test::check(
          s.runUntil(2s, [](Station const& st) { return st.guard.fault() == TipFault::none; }),
          "cleared");
        Test::check(s.secondsSince(back) <= 1.05, "within one probe period");
        Test::check(healthyRun(s, 10s), "heats up");
        Test::check(s.guard.fault() == TipFault::none, name(s.guard.fault()));
    }

    Test::testCase("open heater, good sensor: Er7 holds, probe heat only");
    {
        Station s{};
        s.heaterPresent = false;
        Test::check(s.runUntilFault(1s), "held");
        Test::check(s.guard.fault() == TipFault::noCurrent, name(s.guard.fault()));
        auto const at = s.halfCycles;
        s.run(10s);
        Test::check(s.guard.fault() == TipFault::noCurrent, "still held");
        Test::check(s.halfCycles - at > 900, "ran");
    }

    Test::testCase(
      "Er7 then a broken sensor in a good tip: the next heat-up trips at once (latched)");
    {
        Station s{};
        s.heaterPresent = false;
        s.sensor        = Sensor::deadAtZero;
        s.run(2s);
        Test::check(s.guard.fault() == TipFault::noCurrent, name(s.guard.fault()));
        s.heaterPresent  = true;
        auto const since = s.now;
        Test::check(s.runUntil(4s, [](Station const& st) { return st.guard.latched(); }),
                    "latched");
        Test::check(s.secondsSince(since) <= 3.6,
                    "a probe period, the fast window, the sensor test");
        std::printf("  Er7 then dead sensor: %s %.2f s after the tip was back\n",
                    name(s.guard.fault()),
                    s.secondsSince(since));
    }

    Test::testCase(
      "front end driven high, tip in the handle: Er4 within 0.4 s, nothing heats while it holds");
    {
        Station s{};
        Test::check(healthyRun(s, 2s), "reaches the setpoint");
        s.sensor         = Sensor::topRail;
        auto const since = s.now;
        Test::check(s.runUntilFault(1s), "held");
        Test::check(s.guard.fault() == TipFault::overRange, name(s.guard.fault()));
        Test::check(s.secondsSince(since) <= 0.4,
                    "five readings that count (+ the mean), 70 ms apart at most");
        Test::check(!s.guard.latched(), "not latched");
        s.run(30s);
        Test::check(s.guard.fault() == TipFault::overRange, "stays implausible: keeps Er4");
        Test::check(s.heatedWhileHeld == 0, "nothing heated");

        Test::testCase("Er4: a plausible reading again clears it after 3 s, then a normal heat-up");
        s.sensor        = Sensor::healthy;
        auto const back = s.now;
        Test::check(
          s.runUntil(5s, [](Station const& st) { return st.guard.fault() == TipFault::none; }),
          "cleared");
        double const after = s.secondsSince(back);
        Test::check(after >= 2.99 && after <= 3.1, "after the 3 s hold");
        std::printf("  Er4 cleared %.2f s after the reading was plausible\n", after);
        Test::check(s.heatedWhileHeld == 0, "nothing heated while it held");
        Test::check(healthyRun(s, 10s), "heats up");
        Test::check(s.guard.fault() == TipFault::none, name(s.guard.fault()));
    }

    Test::testCase("Er4 with the remove signal set: no Er4 at all");
    {
        Station s{};
        s.sensor     = Sensor::topRail;
        s.tipRemoved = true;
        s.run(5s);
        Test::check(s.guard.fault() != TipFault::overRange, name(s.guard.fault()));
    }

    Test::testCase(
      "Er4 with a flickering contact (plausible 0.5 s, open 0.1 s): never clears early");
    {
        Station s{};
        s.sensor = Sensor::topRail;
        s.run(200ms);
        Test::check(s.guard.fault() == TipFault::overRange, name(s.guard.fault()));
        for(int i = 0; i < 20; ++i) {
            s.sensor = Sensor::healthy;
            s.run(500ms);
            s.sensor = Sensor::topRail;
            s.run(100ms);
        }
        Test::check(s.guard.fault() == TipFault::overRange, "still held after 12 s of flicker");
        Test::check(s.heatedWhileHeld == 0, "nothing heated");
        s.sensor        = Sensor::healthy;
        auto const last = s.now;
        s.runUntil(5s, [](Station const& st) { return st.guard.fault() == TipFault::none; });
        Test::check(s.guard.fault() == TipFault::none, "clears once steady");
        Test::check(s.secondsSince(last) >= 2.99, "3 s after the last flicker");
    }

    Test::testCase(
      "Er4, then a sensor that is really broken (dead at zero): clears, then latches at once");
    {
        Station s{};
        s.sensor = Sensor::topRail;
        s.run(200ms);
        Test::check(s.guard.fault() == TipFault::overRange, name(s.guard.fault()));
        s.sensor = Sensor::deadAtZero;
        s.runUntil(4s, [](Station const& st) { return st.guard.fault() == TipFault::none; });
        Test::check(s.guard.fault() == TipFault::none, "Er4 cleared: 0 °C is plausible");
        auto const since = s.now;
        Test::check(s.runUntil(3s, [](Station const& st) { return st.guard.latched(); }),
                    "latched");
        Test::check(s.secondsSince(since) <= 1.15, "within the fast window");
        std::printf("  after Er4: %s %.2f s after the recovery\n",
                    name(s.guard.fault()),
                    s.secondsSince(since));
    }

    Test::testCase(
      "cartridge out of the handle from the boot (112/619 °C in turn, mean 365): Er10 at the 5th "
      "jump, "
      "before the first heat");
    {
        Station s{};
        s.sensor        = Sensor::floating;
        s.heaterPresent = false;
        Test::check(s.runUntilFault(1s), "held");
        Test::check(s.guard.fault() == TipFault::jumping, name(s.guard.fault()));
        Test::check(s.halfCycles == safetyConfig::jumpConversions + 1,
                    "the first conversion, then 5 jumps");
        Test::check(s.halfCycles < safetyConfig::currentZeroSamples,
                    "before the current zero lets it heat");
        s.run(10s);
        Test::check(s.guard.fault() == TipFault::jumping, "still Er10, never a latch");
        Test::check(s.switchedOn == 0, "the switch never closed (no Er7 probes either)");

        Test::testCase(
          "cartridge back: Er10 clears 3 s after the reading is steady, then a normal heat-up");
        s.sensor        = Sensor::healthy;
        s.heaterPresent = true;
        auto const back = s.now;
        Test::check(
          s.runUntil(5s, [](Station const& st) { return st.guard.fault() == TipFault::none; }),
          "cleared");
        double const after = s.secondsSince(back);
        // put in during a scan: its rest comes on top
        Test::check(after >= 2.99 && after <= 3.95, "after the 3 s hold");
        std::printf("  Er10 cleared %.2f s after the cartridge was back\n", after);
        Test::check(s.switchedOn == 0, "nothing heated while it held");
        Test::check(healthyRun(s, 10s), "heats up");
        Test::check(s.guard.fault() == TipFault::none, name(s.guard.fault()));
        s.floatingLeft = 1;   // one disturbed conversion after the recovery, two jumps: no fault
        s.run(1s);
        Test::check(s.guard.fault() == TipFault::none, name(s.guard.fault()));
    }

    Test::testCase(
      "cartridge pulled in use, no remove signal: Er10 within 0.4 s, the switch stays open");
    {
        Station s{};
        Test::check(healthyRun(s, 2s), "reaches the setpoint");
        s.sensor         = Sensor::floating;
        s.heaterPresent  = false;
        auto const since = s.now;
        Test::check(
          s.runUntil(1s, [](Station const& st) { return st.guard.fault() == TipFault::jumping; }),
          "held");
        Test::check(s.secondsSince(since) <= 0.4, "five readings that count, 70 ms apart at most");
        auto const on = s.switchedOn;
        s.run(10s);
        Test::check(s.guard.fault() == TipFault::jumping, name(s.guard.fault()));
        Test::check(s.switchedOn == on, "the switch never closed while it held");
    }

    Test::testCase(
      "jumpConversions - 1 jumps in a row (a short disturbance): no fault; one more: Er10");
    {
        Station s{};
        Test::check(healthyRun(s, 2s), "reaches the setpoint");
        s.floatingLeft = static_cast<int>(safetyConfig::jumpConversions) - 2;   // in, between, out
        s.run(2s);
        Test::check(!s.sawFault, name(s.lastFault));
        s.floatingLeft = static_cast<int>(safetyConfig::jumpConversions) - 1;
        Test::check(s.runUntilFault(1s), "held");
        Test::check(s.guard.fault() == TipFault::jumping, name(s.guard.fault()));
    }

    Test::testCase("Er10 with the remove signal set: no Er10 at all");
    {
        Station s{};
        s.sensor     = Sensor::floating;
        s.tipRemoved = true;
        s.run(5s);
        Test::check(s.guard.fault() != TipFault::jumping, name(s.guard.fault()));
    }

    Test::testCase(
      "Er10 with a flickering contact (steady 0.5 s, floating 0.1 s): never clears early");
    {
        Station s{};
        s.sensor = Sensor::floating;
        s.run(200ms);
        Test::check(s.guard.fault() == TipFault::jumping, name(s.guard.fault()));
        for(int i = 0; i < 20; ++i) {
            s.sensor = Sensor::healthy;
            s.run(500ms);
            s.sensor = Sensor::floating;
            s.run(100ms);
        }
        Test::check(s.guard.fault() == TipFault::jumping, "still held after 12 s of flicker");
        Test::check(s.switchedOn == 0, "nothing heated");
        s.sensor        = Sensor::healthy;
        auto const last = s.now;
        s.runUntil(5s, [](Station const& st) { return st.guard.fault() == TipFault::none; });
        Test::check(s.guard.fault() == TipFault::none, "clears once steady");
        Test::check(s.secondsSince(last) >= 2.99, "3 s after the last flicker");
    }
}

}   // namespace

int main() {
    healthyCases();
    latchedCases();
    heldCases();
    return Test::finish();
}
