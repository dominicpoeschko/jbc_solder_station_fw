//
// Created by patrick on 1/5/22.
//

#include "HWConfig.hpp"
#include "HalfCycleTimer.hpp"
#include "TimingConfig.hpp"
#include "TipGuard.hpp"
#include "TipReading.hpp"
#include "TipStats.hpp"
#include "remote/Outputs.hpp"
#include "remote/Units.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <kvasir/Atomic/CriticalSection.hpp>
#include <kvasir/Control/Pid.hpp>
#include <tuple>

#pragma once

template<typename Clock, typename HeaterPid, auto const& Gains, typename ZCD, typename Evsys>
struct Temp {
    enum class State : uint8_t { init, waitTemp, waitCurrentStart, waitCurrent, waitHeaterTurnOff };
    /// The tip's temperatures (the tip minus the cold junction: no cold-junction compensation) and differences, in
    /// 0.01 °C integers (TipReading.hpp); the guard takes them as floats.
    using Centi = TipReading::Centi;

    /// The PID's output as heated half-cycles, every half-cycle (TipReading::Delivery): evenly spread, the two mains
    /// polarities within one half-cycle of each other - no DC into the transformer. Until 2026-11-07 the PID ran every
    /// 10 half-cycles and heated its on-cycles first (plans/jbc_measurement_control/control.md).
    TipReading::Delivery delivery{};
    /// Er1's "full power" (TipGuard::powerUpdate): the PID's output above this, per mille - where the burst before
    /// heated all of its 10 half-cycles (ceil(out / 100 - 0.2) = 10), so Er1's window starts as it did.
    static constexpr std::int32_t fullPowerAbove = 920;

    Centi         lastTempVal{};
    std::uint16_t lastCurrentVal{};   // summed counts

    Centi lastTempRawVal{};
    // the two-sample mean starts at the first sample: from 0 it showed the PID half the iron's
    // temperature on the first update (up to a full burst of heat on a warm restart)
    bool haveTempRawVal{false};

    State                      s{State::init};
    HeaterPid                  pid{Gains};
    typename Clock::time_point lastPidAt{};
    bool                       heaterOn{false};
    bool                       tip1Sleep{false};
    bool                       tip1Remove{false};

    /// Set by the main loop (Application: the transformer too hot): the interrupt switches the heater on while clear only.
    std::atomic<bool> inhibited{false};
    /// The reading or the current did not answer the heating (TipGuard.hpp): the heater held off - until a power
    /// cycle, or for Er4/Er7/Er10 until the cause is gone.
    TipGuard<typename Clock::time_point> guard{};
    /// Crossings at which the heater was still on because the half-cycle timer's switch-off had not come
    /// (beforeCrossing): the conversion's interrupt switched it off there.
    std::uint32_t lateSwitchOffs{};
    /// Current conversions that never came (State::wait_current): the main loop switched the heater off.
    std::uint32_t currentTimeOuts{};

    typename Clock::time_point currentStartedAt{};
    typename Clock::time_point heaterOnAt{};

    Centi setPoint{};

    void setTemp(Centi v) { setPoint = v; }

    /// What the tip interrupt converts its count with (TipReading.hpp); the remote sets it from the main loop.
    TipReading::Calibration calibration{TipReading::defaultCalibration};

    void setCalibration(TipReading::Calibration const& c) {
        Kvasir::criticalSection([&] { calibration = c; });
    }

    /// What the tip conversions since the last take() came to (remote/Remote.hpp's Telemetry).
    struct Window {
        Centi         sum{};   // 255 conversions at most: 255 * 731 °C fits
        Centi         min{};
        Centi         max{};
        std::uint8_t  samples{};
        std::uint8_t  heated{};
        std::uint16_t rawTemp{};
        std::uint16_t
          rawTempMin{};   // the single conversions (the PID and min/max above get two-sample means)
        std::uint16_t rawTempMax{};
        Centi maxStep{};   // the largest step between two conversions in a row (TipGuard Er10)
        std::uint16_t           rawCurrent{};
        Protocol::HalfCycles100 pidOut{};
        Centi                   setPoint{};
    };

    Window window{};
    /// ADC interrupts since boot.
    std::uint32_t conversions{};

    /// The window so far, and a new one started; the ADC interrupt fills it.
    Window take() {
        return Kvasir::criticalSection([&] {
            auto w   = window;
            w.pidOut = Protocol::HalfCycles100{
              static_cast<std::uint16_t>(std::clamp<std::int32_t>(pid.output(), 0, 1000)),
              Protocol::hundredths};
            w.setPoint = setPoint;
            window     = Window{};
            return w;
        });
    }

    /// New gains (remote/Remote.hpp), taken at the next conversion; the loop starts again from P only,
    /// as after a reset, so no stale integral or derivative of the old gains drives the heater.
    void setGains(typename HeaterPid::Gains const& g) {
        Kvasir::criticalSection([&] {
            pid.setGains(g);
            pid.reset();
        });
    }

    // -- the heater's 1 Hz report (main.cpp's metrics) -----------------------------------------------------------------
    using Guard     = TipGuard<typename Clock::time_point>;
    using MilliAmps = typename Guard::MilliAmps;
    /// The PID's terms and output: per mille of full power (the output's 0..1000).
    using Duty = mp_units::quantity<mp_units::per_mille, std::int32_t>;
    /// The guard's heat (mA x clock ticks) for a metric: mA s (a 64-bit division - once a second, in the main loop).
    using MilliAmpSeconds
      = mp_units::quantity<Guard::milliAmps * mp_units::si::second, std::int32_t>;

    static MilliAmpSeconds milliAmpSeconds(typename Guard::Charge c) {
        return mp_units::value_cast<std::int32_t>(
          c.force_in(Guard::milliAmps * mp_units::si::second));
    }

    /// What the heater did since the last takeHeaterReport(), and its state now.
    struct HeaterReport {
        Duty          p;
        Duty          i;
        Duty          d;
        Duty          out;
        std::uint16_t positive;   ///< heated half-cycles of each mains polarity
        std::uint16_t negative;
        std::int32_t
          net;   ///< positive minus negative since the boot: the transformer's DC, in half-cycles
        std::uint16_t peaks;   ///< heated current conversions
        MilliAmps     peakSum;
        MilliAmps     peakMax;
        std::int32_t  currentZero;   ///< the current sensor's zero, ADC counts (the 16-bit scale)
        typename Guard::Charge
          noRiseOwed;   ///< Er2 / Er5: the heat owed an answer, and the rise seen
        typename Guard::Charge unreachedOwed;
        Centi                  riseSeen;
        bool ptcSeen;   ///< the heater's PTC seen: the current trusted (TipGuard Er2)
        /// The unheated half-cycles' current, [0] positive and [1] negative mains polarity: a switch that does not
        /// open, and which of its two MOSFETs (plans/jbc_stuck_switch)
        std::array<typename Guard::OffCurrent, 2> offCurrent;
    };

    std::uint16_t                             heatedPositive_{};
    std::uint16_t                             heatedNegative_{};
    std::array<typename Guard::OffCurrent, 2> lastOffCurrent_{};
    std::uint16_t                             stuckOutputs_{};
    std::uint16_t                             stuckForced_{};
    std::int32_t                              heatedNet_{};
    std::uint16_t                             peaks_{};
    MilliAmps                                 peakSum_{};
    MilliAmps                                 peakMax_{};

    HeaterReport takeHeaterReport() {
        return Kvasir::criticalSection([&] {
            HeaterReport const r{
              .p             = Duty{pid.proportional(), mp_units::per_mille},
              .i             = Duty{    pid.integral(), mp_units::per_mille},
              .d             = Duty{  pid.derivative(), mp_units::per_mille},
              .out           = Duty{      pid.output(), mp_units::per_mille},
              .positive      = heatedPositive_,
              .negative      = heatedNegative_,
              .net           = heatedNet_,
              .peaks         = peaks_,
              .peakSum       = peakSum_,
              .peakMax       = peakMax_,
              .currentZero   = guard.currentZero(),
              .noRiseOwed    = guard.noRiseOwed(),
              .unreachedOwed = guard.unreachedOwed(),
              .riseSeen      = guard.riseSeen(),
              .ptcSeen       = guard.ptcSeen(),
              .offCurrent    = guard.takeOffCurrent()
            };
            heatedPositive_ = 0;
            heatedNegative_ = 0;
            peaks_          = 0;
            peakSum_        = MilliAmps{};
            peakMax_        = MilliAmps{};
            lastOffCurrent_ = r.offCurrent;
            return r;
        });
    }

    /// The off current of the last takeHeaterReport() (the 1 Hz report): for the remote's Diagnostics. Main loop only.
    [[nodiscard]] std::array<typename Guard::OffCurrent,
                             2> const&
    lastOffCurrent() const {
        return lastOffCurrent_;
    }

    /// At Er9's trip, before the safe state: the outputs high (read back from the pins) and those forced - which switch
    /// was the open one. Written once by the ADC interrupt; read after guard.fault() says stuckOn (the interrupt has
    /// ended by then: one core).
    [[nodiscard]] std::uint16_t stuckOutputs() const { return stuckOutputs_; }

    [[nodiscard]] std::uint16_t stuckForced() const { return stuckForced_; }

    /// Heating allowed now: not held by the transformer limit or the tip guard (Er4/Er7/Er10 or a latch).
    [[nodiscard]] bool heatAllowed() const {
        return !inhibited.load(std::memory_order_relaxed) && guard.fault() == TipFault::none;
    }

    using HeaterPin = HW::Pin::Tip1Sw;

    // -- the half-cycle timer (HalfCycleTimer.hpp): the peak's current conversion and the switch-off, from TC4 -------
    using Timer = HalfCycleTimer<Evsys>;

    /// What the tip conversions tell beyond the reading (TipStats.hpp), for the remote's 1 Hz metrics.
    using Stats = TipStats<std::chrono::duration<std::uint16_t, typename Timer::Ticks::period>>;
    Stats stats{};

    Stats takeStats() {
        return Kvasir::criticalSection([&] { return stats.take(); });
    }

    /// The heater goes off this long before the next crossing is due, so the crossing's tip conversion sees it off.
    static constexpr auto offBeforeCrossing = std::chrono::microseconds{600};
    /// A state the timer ends, still there this long after the tip conversion: the timer did not come (main loop).
    static constexpr auto timerStuckAfter = std::chrono::milliseconds{25};

    /// The timing as it happened since the last takeTiming() (main.cpp's loop report): how far ahead of each
    /// crossing the switch-off came (the half-cycle as measured, edge to edge, minus the timer's count when compare 1's
    /// interrupt switched off - its own latency included), crossings that came before it, and how late the zero-cross
    /// interrupt ran after the edge.
    struct Timing {
        typename Clock::duration offMarginMin{};
        typename Clock::duration offMarginMax{};
        std::uint32_t            offs{};
        std::uint32_t            crossingFirst{};
        std::uint16_t            eicLatencyMaxTicks{};
    };

    Timing                     timing_{};
    typename Clock::time_point lastTipAt_{};
    std::uint16_t offAtTicks_{};   // the timer's count at the switch-off (beforeCrossing)
    bool          offFired_{false};
    /// The main loop ended a state the timer should have (timerStuckAfter): the heater off from there.
    std::uint32_t timerMisses{};

    Timing takeTiming() {
        return Kvasir::criticalSection([&] {
            auto const t = timing_;
            timing_      = Timing{};
            return t;
        });
    }

    /// TC4's interrupt (ApplicationConfig.hpp HalfCycleIsr), the ADC's priority: the two never interrupt each other.
    void onTimer() {
        Timer::onIsr([this] { atPeak(); }, [this] { beforeCrossing(); });
    }

    /// The zero-cross interrupt (ZCD::onCrossing, ApplicationConfig.hpp): this half-cycle's compares, and how the
    /// last one's switch-off went.
    void onCrossing(typename Clock::duration ended,
                    typename Clock::duration next) {
        auto const late
          = std::chrono::duration_cast<typename Timer::Ticks>(ZCD::lastEdgeAge).count();
        timing_.eicLatencyMaxTicks
          = std::max(timing_.eicLatencyMaxTicks, static_cast<std::uint16_t>(late));
        Timer::schedule(next, offBeforeCrossing);
        if(offFired_) {
            auto const margin = ended
                              - std::chrono::duration_cast<typename Clock::duration>(
                                  typename Timer::Ticks{offAtTicks_});
            timing_.offMarginMin
              = timing_.offs == 0 ? margin : std::min(timing_.offMarginMin, margin);
            timing_.offMarginMax
              = timing_.offs == 0 ? margin : std::max(timing_.offMarginMax, margin);
            ++timing_.offs;
        } else {
            ++timing_
                .crossingFirst;   // the half-cycle was shorter than its switch-off (or the first one)
        }
        offFired_ = false;
    }

    /// ZCD::edgeAge once the timer runs: the time since the edge that restarted it.
    static typename Clock::duration sinceEdge() {
        return std::chrono::duration_cast<typename Clock::duration>(
          typename Timer::Ticks{Timer::count()});
    }

    /// Compare 0, the half-cycle's peak: the current conversion and the sleep/remove sensing (it reads them back in
    /// the conversion's interrupt). Nothing when this half-cycle had no tip conversion.
    void atPeak() {
        if(s != State::waitCurrentStart) { return; }
        s                = State::waitCurrent;
        currentStartedAt = Clock::now();
        apply(write(regs::INPUTCTRL::MUXPOSValC::pin3));
        apply(regs::SWTRIG::overrideDefaults(set(regs::SWTRIG::start)));
        enableTipPositionMeasurement();
    }

    /// Compare 1, offBeforeCrossing ahead of the next crossing: the heater off whatever the state (forced pins stay
    /// as forced). A current conversion still on its way finishes first (its interrupt moves the state on; the next
    /// crossing's conversion then switches off and starts over: the late switch-off below).
    void beforeCrossing() {
        switchOff();
        offAtTicks_ = Timer::count();
        offFired_   = true;
        if(s == State::waitHeaterTurnOff || s == State::waitCurrentStart) { s = State::waitTemp; }
    }

    using regs = Kvasir::Peripheral::ADC::Registers<>;

    std::atomic<bool> newTemp{false};

    // -- ForceOutputs (remote/Protocol.hpp): the bench drives the heater path and tip switches itself ----------------
    // While any output is forced the loop does not heat (no PID, no switchOn) and writes no forced pin; the tip guard
    // still judges every conversion, with the forced heater circuit (heaterOn = forcedHeat()) as "heating". A latched
    // guard trip ends it with the safe state; the hold time, the transformer limit (turn()) and the remote's latch
    // release it.

    template<std::uint16_t Bit, typename Pin>
    struct OutputPin {
        static constexpr std::uint16_t bit = Bit;
        using pin                          = Pin;
    };

    /// Protocol::Output's bits and their pins (HWConfig.hpp).
    using OutputPins = std::tuple<OutputPin<Protocol::tipComSw, HW::Pin::TipComSw>,
                                  OutputPin<Protocol::tip1Sw, HW::Pin::Tip1Sw>,
                                  OutputPin<Protocol::tip2Sw, HW::Pin::Tip2Sw>,
                                  OutputPin<Protocol::tip3Sw1, HW::Pin::Tip3Sw1>,
                                  OutputPin<Protocol::tip3Sw2, HW::Pin::Tip3Sw2>,
                                  OutputPin<Protocol::select48V, HW::Pin::select_24_48>,
                                  OutputPin<Protocol::sleepSw, HW::Pin::SleepSw>,
                                  OutputPin<Protocol::tip1TcSw, HW::Pin::Tip1TcSw>,
                                  OutputPin<Protocol::tip2TcSw, HW::Pin::Tip2TcSw>,
                                  OutputPin<Protocol::tip3TcSw1, HW::Pin::Tip3TcSw1>,
                                  OutputPin<Protocol::tip3TcSw2, HW::Pin::Tip3TcSw2>>;

    template<typename F>
    static void forEachOutput(F&& f) {
        [&]<typename... P>(std::tuple<P...>*) { (f(P{}), ...); }(static_cast<OutputPins*>(nullptr));
    }

    /// The outputs in `bits` to the levels in `levels`.
    static void writeOutputs(std::uint16_t bits,
                             std::uint16_t levels) {
        forEachOutput([&](auto o) {
            using O = decltype(o);
            if((bits & O::bit) == 0) { return; }
            if((levels & O::bit) != 0) {
                apply(set(typename O::pin{}));
            } else {
                apply(clear(typename O::pin{}));
            }
        });
    }

    /// The outputs whose pin is high now, read back from the pins (an output keeps its input buffer: atsam Io.hpp).
    [[nodiscard]] static std::uint16_t outputLevels() {
        std::uint16_t v{};
        forEachOutput([&](auto o) {
            using O = decltype(o);
            if(apply(read(typename O::pin{}))) { v = static_cast<std::uint16_t>(v | O::bit); }
        });
        return v;
    }

    std::atomic<std::uint16_t> forcedMask{0};
    std::uint16_t              forcedValues{};
    typename Clock::time_point forcedUntil{};

    [[nodiscard]] bool forcing() const { return forcedMask.load(std::memory_order_relaxed) != 0; }

    [[nodiscard]] bool isForced(std::uint16_t bit) const {
        return (forcedMask.load(std::memory_order_relaxed) & bit) != 0;
    }

    /// Tip 1's heater circuit closed by the force: the common switch forced on (the loop holds it off otherwise) and
    /// tip 1's switch on (forced, or as the station keeps it).
    [[nodiscard]] bool forcedHeat() const {
        bool const com  = isForced(Protocol::tipComSw) && (forcedValues & Protocol::tipComSw) != 0;
        bool const tip1 = !isForced(Protocol::tip1Sw) || (forcedValues & Protocol::tip1Sw) != 0;
        return com && tip1;
    }

    /// `mask` driven to `values` until `until` (mask 0: release). Not once the tip guard latched: the safe state stays.
    void force(std::uint16_t              mask,
               std::uint16_t              values,
               typename Clock::time_point until) {
        Kvasir::criticalSection([&] {
            if(guard.latched()) {
                dropForce();
                return;
            }
            auto const was = forcedMask.load(std::memory_order_relaxed);
            if(mask == 0 && was == 0) { return; }   // nothing to release: the loop's burst goes on
            writeOutputs(static_cast<std::uint16_t>(was & ~mask),
                         Protocol::idleOutputs);   // released ones
            forcedValues = static_cast<std::uint16_t>(values & mask);
            forcedUntil  = until;
            forcedMask.store(mask, std::memory_order_relaxed);
            // the loop's own heating stops: the common switch off unless forced, the burst forgotten
            writeOutputs(static_cast<std::uint16_t>(Protocol::tipComSw & ~mask), 0);
            apply(clear(HW::Pin::b10{}));
            writeOutputs(mask, forcedValues);
            delivery.reset();
            heaterOn   = forcedHeat();
            heaterOnAt = Clock::now();
        });
    }

    /// Every forced output back to the station's own level; the loop heats again from its next PID update.
    void releaseForce() { force(0, 0, {}); }

    /// The force forgotten without touching a pin: before the safe state, which sets every pin itself.
    void dropForce() {
        forcedMask.store(0, std::memory_order_relaxed);
        forcedValues = 0;
    }

    /// `now`: the conversion's time (adcCallback reads the clock once).
    void switchOn(typename Clock::time_point now) {
        if(forcing() || inhibited.load(std::memory_order_relaxed) || !guard.mayHeat(now)) {
            return;
        }
        apply(HW::heat<true>(), set(HeaterPin{}));
        heaterOn   = true;
        heaterOnAt = now;
    }

    /// Once the tip guard latched: every heater and tip switch off (the safe state every fatal path and the 1 h exit
    /// run), and no later switch-off selects the tip again; switchOn() refuses from then on - a ForceOutputs ends there
    /// too. A fault that clears by itself (Er4, Er7, Er10) keeps the tip selected: its recovery needs the thermocouple
    /// and the current. While outputs are forced, only the unforced ones of the heater circuit are switched off.
    void switchOff() {
        if(guard.latched()) {
            dropForce();
            HW::PinConfig::safeState();
            heaterOn = false;
            return;
        }
        if(forcing()) {
            auto const mine
              = static_cast<std::uint16_t>((Protocol::tipComSw | Protocol::tip1Sw)
                                           & ~forcedMask.load(std::memory_order_relaxed));
            writeOutputs(mine, Protocol::idleOutputs);
            apply(clear(HW::Pin::b10{}));
            heaterOn = forcedHeat();
            return;
        }
        apply(HW::heat<false>(), set(HeaterPin{}));
        heaterOn = false;
    }

    /// A tip guard fault, just now: off at once, from the ADC interrupt - not when the main loop comes round.
    void tripOff() {
        switchOff();
        delivery.reset();
    }

    void adcCallback() {
        std::uint16_t const val
          = static_cast<std::uint16_t>(apply(read(regs::RESULT::result)) * AdcTiming::resultScale);
        // one clock read for the whole interrupt (each is ~50 cycles of SysTick and overrun reads)
        auto const now = Clock::now();
        ++conversions;

        if(s == State::waitTemp) {
            lastTipAt_           = now;
            Centi const tempVal  = TipReading::temperature(val, calibration);
            Centi const previous = haveTempRawVal ? lastTempRawVal : tempVal;
            lastTempVal          = TipReading::mean(tempVal, previous);
            haveTempRawVal       = true;
            newTemp.store(true, std::memory_order::relaxed);
            lastTempRawVal = tempVal;
            s              = State::waitCurrentStart;

            // this half-cycle's mains polarity: the zero-cross interrupt toggles it at every edge (it runs long before
            // the ~0.43 ms conversion ends)
            bool const   positive = ZCD::edge;
            std::int32_t out{};
            if(forcing()) {
                // the bench drives the switches (ForceOutputs): no PID, no delivery; the guard below judges the forced
                // heater circuit
                delivery.reset();
                heaterOn = forcedHeat();
            } else {
                // every half-cycle, in integers (ApplicationConfig.hpp HeaterPid): 0.01 °C in, per mille of full power
                // out; dt from the 48 MHz ticks to ms is a shift and a 32-bit division (the Pid's duration overload)
                out       = pid.update(TipReading::count(setPoint),
                                       TipReading::count(lastTempVal),
                                       now - lastPidAt);
                lastPidAt = now;
                if(delivery.due(out, positive)) { switchOn(now); }
                // held off (the transformer limit, a guard fault): the loop starts from P again once free, no
                // integral wound up meanwhile
                if(!heatAllowed()) { pid.reset(); }
            }

            if(guard.conversion(now, val, tempVal, lastTempVal, setPoint, heaterOn, tip1Remove)) {
                tripOff();
            }
            if(heaterOn) {
                if(!forcing()) { delivery.heated(positive); }
                if(positive) {
                    ++heatedPositive_;
                    ++heatedNet_;
                } else {
                    ++heatedNegative_;
                    --heatedNet_;
                }
            }
            // Er1 (a cold reading at full power): full = the PID asks for it and the transformer limit does not hold
            // it off (a heater held off does not warm the tip either); a forced heater is not the loop's
            if(guard.powerUpdate(now,
                                 lastTempVal,
                                 !forcing() && out > fullPowerAbove
                                   && !inhibited.load(std::memory_order_relaxed)))
            {
                tripOff();
            }

            window.rawTemp = val;
            if(window.samples == 0) {
                window.min        = lastTempVal;
                window.max        = lastTempVal;
                window.rawTempMin = val;
                window.rawTempMax = val;
                window.maxStep    = Centi{};
            }
            if(window.samples != 0xFF) {   // nobody took it for 2.5 s: the window stops growing
                window.min        = std::min(window.min, lastTempVal);
                window.max        = std::max(window.max, lastTempVal);
                window.rawTempMin = std::min(window.rawTempMin, val);
                window.rawTempMax = std::max(window.rawTempMax, val);
                window.maxStep = std::max(window.maxStep, TipReading::distance(tempVal, previous));
                window.sum += lastTempVal;
                ++window.samples;
                if(heaterOn) { ++window.heated; }
            }
            // last in the tip branch: heaterOn is this half-cycle's (the next conversion follows it)
            stats.tip(tempVal, ZCD::edge, heaterOn, typename Stats::Ticks{Timer::count()});
        } else if(s == State::waitCurrent) {
            stats.current(
              typename Stats::Ticks{static_cast<std::uint16_t>(Timer::count() - Timer::peak())});
            lastCurrentVal    = val;
            window.rawCurrent = val;
            // ZCD::edge: still this half-cycle's polarity (the peak comes ~5 ms before the next edge)
            if(guard.currentSample(now, val, heaterOn, ZCD::edge)) {
                if(guard.fault() == TipFault::stuckOn) {
                    // which switch was the open one: the pins before the safe state changes them
                    stuckOutputs_ = outputLevels();
                    stuckForced_  = forcedMask.load(std::memory_order_relaxed);
                }
                tripOff();
            }
            if(heaterOn) {
                auto const a = guard.lastHeatedCurrent();
                ++peaks_;
                peakSum_ += a;
                peakMax_ = std::max(peakMax_, a);
            }
            s = State::waitHeaterTurnOff;
            apply(write(regs::INPUTCTRL::MUXPOSValC::pin2));
            measureAndDisableTipPosition();
        } else if(!forcing() && heaterOn && now - heaterOnAt > safetyConfig::lateSwitchOffAfter) {
            // The next zero crossing's conversion with the heater still on: the half-cycle timer's switch-off did
            // not come before it (a half-cycle shorter than the average it was scheduled with, a current conversion
            // still on its way at compare 1). Off here: it costs one half-cycle at most. Not for a conversion soon
            // after the switch-on: noise on the unfiltered zero-cross line.
            switchOff();
            ++lateSwitchOffs;
            s = State::
              waitTemp;   // INPUTCTRL is on the tip already (pin2) in both states that get here
        }
    }

    void turn() {
        auto const currentTime = Clock::now();
        // a ForceOutputs ends by itself, and at once when the transformer is over its limit
        if(forcing() && (currentTime >= forcedUntil || inhibited.load(std::memory_order_relaxed))) {
            releaseForce();
        }

        switch(s) {
        case State::init:
            {
                // the timer before the ADC: both take the zero-cross event, the timer must be there for the first
                Timer::init(ZCD::nextHalf.load(std::memory_order_relaxed), offBeforeCrossing);
                // from here the crossings are timed at their edge (a 32-bit pointer store: the EIC interrupt sees the
                // old or the new hook, both right - the timer counts 0 until its first edge)
                ZCD::edgeAge = &sinceEdge;
                adcinit();
                s = State::waitTemp;
            }
            break;

        case State::waitTemp:
            {
            }
            break;

        case State::waitCurrentStart:
        case State::waitHeaterTurnOff:
            {
                // the half-cycle timer ends both (atPeak, beforeCrossing); still here long after the tip conversion,
                // it did not come: the heater off from here, and the next crossing starts over
                Kvasir::criticalSection([&] {
                    if((s != State::waitCurrentStart && s != State::waitHeaterTurnOff)
                       || currentTime - lastTipAt_ <= timerStuckAfter)
                    {
                        return;
                    }
                    switchOff();
                    ++timerMisses;
                    s = State::waitTemp;
                });
            }
            break;

        case State::waitCurrent:
            {
                // the conversion never came (the ADC stopped): the heater must not wait for it
                if(currentTime - currentStartedAt > safetyConfig::currentConversionTimeOut) {
                    Kvasir::criticalSection([&] {
                        if(s != State::waitCurrent) { return; }
                        switchOff();
                        ++currentTimeOuts;
                        apply(write(regs::INPUTCTRL::MUXPOSValC::pin2));
                        writeOutputs(
                          static_cast<std::uint16_t>(Protocol::sleepSw
                                                     & ~forcedMask.load(std::memory_order_relaxed)),
                          0);
                        s = State::waitTemp;
                    });
                }
            }
            break;
        }
    }

    void measureAndDisableTipPosition() {
        auto const signals = apply(read(HW::Pin::Tip1Sleep{}, HW::Pin::Tip1Remove{}));
        tip1Sleep          = !(get<0>(signals));
        tip1Remove         = !(get<1>(signals));
        if(!isForced(Protocol::sleepSw)) { apply(clear(HW::Pin::SleepSw{})); }
    }

    void enableTipPositionMeasurement() {
        if(!isForced(Protocol::sleepSw)) { apply(set(HW::Pin::SleepSw{})); }
    }

    /// The ADC as src/AdcTiming.hpp describes it (DS40001882L sections there): CLK_ADC 48 MHz / 32 = 1.5 MHz, 64
    /// samples accumulated and shifted right by 2 to the 16-bit scale, VREFB 2.5 V, single-ended, gain 1x, the
    /// factory LINEARITY/BIAS calibration, no correction stage.
    void adcinit() {
        using Kvasir::Register::value;
        static_assert(AdcTiming::prescaler == 32, "AdcTiming describes DIV32, as written below");
        apply(Kvasir::PM::Enable<regs::baseAddr>::action{});

        // ADJRES 0: 64 samples shift right by 2 by themselves, 4 not at all (Table 33-2); AdcTiming::resultScale
        // brings both to the 16-bit scale
        auto const sampleNum = [] {
            if constexpr(AdcTiming::samples == 4) {
                return write(regs::AVGCTRL::SAMPLENUMValC::_4);
            } else {
                return write(regs::AVGCTRL::SAMPLENUMValC::_64);
            }
        }();
        apply(
          regs::REFCTRL::overrideDefaults(write(regs::REFCTRL::REFSELValC::arefb)),
          regs::AVGCTRL::overrideDefaults(sampleNum,
                                          write(regs::AVGCTRL::adjres, value<std::uint8_t, 0>())),
          regs::SAMPCTRL::overrideDefaults(
            write(regs::SAMPCTRL::samplen, value<std::uint8_t, AdcTiming::samplen>())),
          regs::CTRLB::overrideDefaults(write(regs::CTRLB::PRESCALERValC::div32),
                                        write(regs::CTRLB::RESSELValC::_16bit)),
          regs::INPUTCTRL::overrideDefaults(write(regs::INPUTCTRL::MUXPOSValC::pin2),
                                            write(regs::INPUTCTRL::MUXNEGValC::gnd)),
          regs::EVCTRL::overrideDefaults(set(regs::EVCTRL::startei)),
          set(regs::INTENSET::resrdy));

        // ADC LINEARITY and BIASCAL from the NVM software calibration area (SAM D21 DS40001882L 10.3.2, Table 10-8)
        auto const cal = Kvasir::Nvm::calibration();
        apply(write(regs::CALIB::linearity_cal, cal.adcLinearity),
              write(regs::CALIB::bias_cal, cal.adcBiasCal));
        apply(Evsys::template setupEventChannel<Evsys::Channel::ch0,
                                                Evsys::Generator::eic_extint12,
                                                Evsys::User::adc_start,
                                                Evsys::Path::asynchronous,
                                                Evsys::Edge::no_evt_output>());
        apply(regs::CTRLA::overrideDefaults(set(regs::CTRLA::enable)));
        apply(makeEnable(Kvasir::Interrupt::adc));
    }

    Centi temp() const { return lastTempVal; }
};
