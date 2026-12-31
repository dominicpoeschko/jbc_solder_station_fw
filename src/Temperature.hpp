//
// Created by patrick on 1/5/22.
//

#include "HWConfig.hpp"
#include "HalfCycleTimer.hpp"
#include "HeatFrame.hpp"
#include "J9Tool.hpp"
#include "SecondTool.hpp"
#include "TimingConfig.hpp"
#include "TipGuard.hpp"
#include "TipReading.hpp"
#include "TipStats.hpp"
#include "Tweezers.hpp"
#include "remote/Outputs.hpp"
#include "remote/Units.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <kvasir/Atomic/CriticalSection.hpp>
#include <kvasir/Control/Pid.hpp>
#include <optional>
#include <tuple>

#pragma once

template<typename Clock, typename HeaterPid, auto const& Gains, typename ZCD, typename Evsys>
struct Temp {
    enum class State : uint8_t { init, waitTemp, waitCurrentStart, waitCurrent, waitHeaterTurnOff };
    /// The tip's temperatures (the tip minus the cold junction: no cold-junction compensation) and differences, in
    /// 0.01 °C integers (TipReading.hpp); the guard takes them as floats.
    using Centi = TipReading::Centi;

    /// When the reading counts, the holder is sensed and the PID's heat goes out (HeatFrame.hpp): advanced by every tip
    /// conversion, and only there.
    HeatFrame    frame{};
    std::int32_t lastOut{};   // the PID's output at the last reading
    /// The cartridge by its current, and the winding switch that follows it (Cartridge.hpp). The interrupt's.
    Cartridge::Selector cartridge{};
    Cartridge::Type appliedType{Cartridge::Type::unknown};   // whose gains and rules are in force
    typename HeaterPid::Gains baseGains{Gains};   // the tunables', before the cartridge's factors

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
    bool                       tipSleep{false};
    bool                       tipRemove{false};

    /// Set by the main loop (Application: the transformer too hot): the interrupt switches the heater on while clear only.
    std::atomic<bool> inhibited{false};
    /// The reading or the current did not answer the heating (TipGuard.hpp): the heater held off - until a power
    /// cycle, or for Er4/Er7/Er10/Er11 until the cause is gone.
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

    /// Tweezers' second arm.
    struct ArmB {
        Centi                   reading{};
        Protocol::HalfCycles100 pidOut{};
    };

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
        std::optional<ArmB>     armB{};

        /// The heated half-cycles' peak currents: [0] the one tip or arm A, [1] arm B.
        struct Heat {
            typename TipGuard<typename Clock::time_point>::MilliAmps sum{};
            std::uint8_t                                             halfCycles{};
            bool clipped{};   // one of them at the ADC's end: more than it says
        };

        std::array<Heat, 2> heat{};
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
            if(arms) {
                auto const out = [](std::int32_t v) {
                    return Protocol::HalfCycles100{
                      static_cast<std::uint16_t>(std::clamp<std::int32_t>(v, 0, 1000)),
                      Protocol::hundredths};
                };
                w.pidOut = out(arms->arms[0].out);
                w.armB   = ArmB{.reading = Tweezers::Scale::real(arms->arms[1].reading),
                                .pidOut  = out(arms->arms[1].out)};
            }
            window = Window{};
            return w;
        });
    }

    /// New gains (remote/Remote.hpp), taken at the next conversion; the loop starts again from P only,
    /// as after a reset, so no stale integral or derivative of the old gains drives the heater.
    void setGains(typename HeaterPid::Gains const& g) {
        Kvasir::criticalSection([&] {
            baseGains = g;
            pid.setGains(Cartridge::gainsFor(baseGains, cartridge.type));
            pid.reset();
            if(arms) { arms->setGains(g); }
        });
    }

    /// cartridge.type changed: its gains and guard rules, the loop starts again from P. Its voltage follows at the next
    /// zero crossing with the heater off (adcCallback).
    void cartridgeChanged() {
        if(Cartridge::sameProfile(appliedType, cartridge.type)) { return; }
        appliedType = cartridge.type;
        pid.setGains(Cartridge::gainsFor(baseGains, cartridge.type));
        pid.reset();
        lastOut = 0;
        frame.reset();   // the rest of the frame was asked for at another power
        guard.cartridge(cartridge.type);
    }

    /// Whatever casts a doubt on the cartridge: unknown again, back to 24 V.
    void dropCartridge() {
        if(!cartridge.drop()) { return; }
        others.doubt();
        cartridgeChanged();
    }

    /// A tool in another connector (SecondTool.hpp): looked for in a frame of its own, no heat before a clean look.
    SecondTool others{};

    /// The look is broken off: the heated connector's thermocouple back on the amplifier.
    void endLook() {
        others.breakOff();
        if(!frame.looking) { return; }
        frame.looking = false;
        writeOutputs(Protocol::tcSwitches | Protocol::tipSwitches, idle);
    }

    /// What the main loop tells the remote about the tools (HeatedSocket.hpp debounces the heated connector's).
    struct ToolsNow {
        SecondTool          others;
        Cartridge::Selector cartridge;
        bool
          openA;   ///< the one tip's or arm A's input: nothing connected (Er10, its reading jumps)
        bool         openB;
        bool         on48;
        J9Tool::Kind kind;   ///< selection 4: what its readings say is in J9
    };

    ToolsNow toolsNow() {
        return Kvasir::criticalSection([&] {
            bool const noTip = arms && arms->emptyHandle();
            return ToolsNow{
              .others    = arms ? arms->others : others,
              .cartridge = cartridge,
              .openA     = noTip || SecondTool::heatedOf(guard) == SecondTool::Heated::open,
              .openB
              = noTip
             || (arms && SecondTool::heatedOf(arms->arms[1].guard) == SecondTool::Heated::open),
              .on48 = !arms && cartridge.on48(),
              .kind = arms ? arms->kind() : J9Tool::Kind::unknown};
        });
    }

    /// The last look (main loop: the log).
    SecondTool othersNow() {
        return Kvasir::criticalSection([&] { return arms ? arms->others : others; });
    }

    // -- tweezers (selection 4): both arms in place of frame and others above; arm A's loop and guard are pid and guard ------------
    using Arms = Tweezers::Pair<HeaterPid, typename Clock::time_point>;
    std::optional<Arms>          arms{};         // while they are selected
    std::optional<Tweezers::Arm> heatingArm{};   // whose half-cycle heats now
    bool sensing{false};   // the holder's pulse is on since this half-cycle's peak

    /// The guard's fault, whichever loop runs.
    [[nodiscard]] TipFault fault() const { return arms ? arms->fault() : guard.fault(); }

    [[nodiscard]] bool latched() const { return latches(fault()); }

    /// The guard that has the fault (tweezers: arm A's without one).
    [[nodiscard]] TipGuard<typename Clock::time_point> const& faultGuard() const {
        if(!arms) { return guard; }
        auto const& a = arms->arms[0].guard;
        auto const& b = arms->arms[1].guard;
        return b.fault() != TipFault::none && b.fault() == arms->fault() ? b : a;
    }

    /// Both arms for the log (main loop); nothing without tweezers.
    struct ArmsNow {
        Centi         a;
        Centi         b;
        std::int32_t  outA;   // per mille of an arm's share
        std::int32_t  outB;
        std::uint32_t wrongHalfWaves;
    };

    /// The tweezers' last whole frame when it is not the one numbered `seen` (main loop).
    std::optional<typename Arms::Trace> armsFrame(std::uint8_t seen) {
        return Kvasir::criticalSection([&]() -> std::optional<typename Arms::Trace> {
            if(!arms || arms->lastFrame().number == seen) { return std::nullopt; }
            return arms->lastFrame();
        });
    }

    /// Tweezers' sensors asked (PulseResponse.hpp), per arm: how often since they were plugged in, and the last answer.
    struct ArmsSensors {
        std::array<std::uint32_t, 2> tests{};
        std::array<Centi, 2>         last{};
    };

    [[nodiscard]] ArmsSensors armsSensors() const {
        return Kvasir::criticalSection([&] {
            if(!arms) { return ArmsSensors{}; }
            auto const& a = arms->arms[0].sensor;
            auto const& b = arms->arms[1].sensor;
            return ArmsSensors{
              .tests = {a.tests(), b.tests()},
              .last  = { a.last(),  b.last()}
            };
        });
    }

    std::optional<ArmsNow> armsNow() {
        return Kvasir::criticalSection([&]() -> std::optional<ArmsNow> {
            if(!arms) { return std::nullopt; }
            auto const& [a, b] = arms->arms;
            return ArmsNow{.a              = Tweezers::Scale::real(a.reading),
                           .b              = Tweezers::Scale::real(b.reading),
                           .outA           = a.out,
                           .outB           = b.out,
                           .wrongHalfWaves = arms->wrongHalfWaves};
        });
    }

    /// One tip in J9 (selection 3), pulled or out of its handle: what comes back may be tweezers, which that loop would heat as
    /// one tip. Asked every main-loop turn; the guard holds the heater for 3 s after a pull.
    [[nodiscard]] bool askJ9Again() {
        if(channel != 3 || forcing() || latched()) { return false; }
        bool const open = Kvasir::criticalSection(
          [&] { return SecondTool::heatedOf(guard) == SecondTool::Heated::open; });
        return j9Watch.askAgain(Clock::now(), open, tipRemove);
    }

    J9Watch<typename Clock::time_point> j9Watch{};   // main loop only

    /// The connector the loop heats and reads (remote/Outputs.hpp), and what its outputs are while it does not heat.
    std::uint8_t  channel{1};
    std::uint16_t idle{Protocol::idleOutputs(1)};

    /// Main loop: another connector, with the heater off. Every tip switch opens before the new one closes, the windings
    /// go to 24 V and the cartridge there has to be named again; the loop and the guard's windows start over. Not once
    /// the guard latched: the safe state stays.
    void setChannel(std::uint8_t c) {
        Kvasir::criticalSection([&] {
            if(c == channel || latched()) { return; }
            apply(HW::heat<false>());
            apply(clear(HW::Pin::select_24_48{}));
            heaterOn = false;
            dropForce();
            endLook();
            frame.reset();
            others.forget();
            pid.reset();
            lastOut   = 0;
            cartridge = Cartridge::Selector{};
            cartridgeChanged();
            guard.cartridge(cartridge.type);
            if(Protocol::connector(c) != Protocol::connector(channel)) {
                tipSleep  = false;
                tipRemove = false;
            }
            channel = c;
            idle    = Protocol::idleOutputs(c);
            writeOutputs(Protocol::tipSwitches | Protocol::tcSwitches, 0);
            writeOutputs(Protocol::tipSwitches | Protocol::tcSwitches, idle);
            heatingArm.reset();
            arms.reset();
            pid.setGains(
              Cartridge::gainsFor(baseGains, cartridge.type));   // tweezers had their own
            if(c == Protocol::tweezers) { arms.emplace(pid, guard, baseGains); }
            haveTempRawVal = false;   // no mean over two connectors
            j9Watch.selected(Clock::now());
        });
    }

    /// The cartridge for the log (main loop).
    Cartridge::Selector cartridgeNow() {
        return Kvasir::criticalSection([&] { return cartridge; });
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
        /// The heated ones' per mains polarity, [0] positive, signed: a diode in the tool's lead (tweezers) shows as one without
        std::array<typename Guard::OffCurrent, 2> onCurrent;
        std::int32_t currentZero;   ///< the current sensor's zero, ADC counts (the 16-bit scale)
        typename Guard::Charge
          noRiseOwed;   ///< Er2 / Er5: the heat owed an answer, and the rise seen
        typename Guard::Charge unreachedOwed;
        Centi                  riseSeen;
        std::uint32_t          sensorTests;   ///< begun since the boot (TipGuard Er2/Er5/Er6)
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
    std::array<typename Guard::OffCurrent, 2> heatedCurrent_{};
    MilliAmps                                 peakSum_{};
    MilliAmps                                 peakMax_{};

    HeaterReport takeHeaterReport() {
        return Kvasir::criticalSection([&] {
            // tweezers: arm A's; arm B's temperature and output are in armsNow()
            auto const&        loop = arms ? arms->arms[0].pid : pid;
            auto&              g    = arms ? arms->arms[0].guard : guard;
            HeaterReport const r{
              .p             = Duty{loop.proportional(), mp_units::per_mille},
              .i             = Duty{    loop.integral(), mp_units::per_mille},
              .d             = Duty{  loop.derivative(), mp_units::per_mille},
              .out           = Duty{      loop.output(), mp_units::per_mille},
              .positive      = heatedPositive_,
              .negative      = heatedNegative_,
              .net           = heatedNet_,
              .peaks         = peaks_,
              .peakSum       = peakSum_,
              .peakMax       = peakMax_,
              .onCurrent     = heatedCurrent_,
              .currentZero   = g.currentZero(),
              .noRiseOwed    = g.noRiseOwed(),
              .unreachedOwed = g.unreachedOwed(),
              .riseSeen      = g.riseSeen(),
              .sensorTests   = g.sensorTests(),
              .offCurrent    = g.takeOffCurrent()
            };
            heatedPositive_ = 0;
            heatedNegative_ = 0;
            peaks_          = 0;
            heatedCurrent_  = {};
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

    /// Heating allowed now: not held by the transformer limit or the tip guard (Er4/Er7/Er10/Er11 or a latch).
    [[nodiscard]] bool heatAllowed() const {
        return !inhibited.load(std::memory_order_relaxed) && guard.fault() == TipFault::none;
    }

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

    /// Compare 0, the half-cycle's peak: the current conversion and, once a frame, the sleep/remove sensing (it reads
    /// them back in the conversion's interrupt). Nothing when this half-cycle had no tip conversion.
    void atPeak() {
        if(s != State::waitCurrentStart) { return; }
        s                = State::waitCurrent;
        currentStartedAt = Clock::now();
        apply(write(regs::INPUTCTRL::MUXPOSValC::pin3));
        apply(regs::SWTRIG::overrideDefaults(set(regs::SWTRIG::start)));
        sensing = arms ? !forcing() && arms->frame.senseHolder() : frame.senseHolder();
        if(sensing) { enableTipPositionMeasurement(); }
    }

    /// Compare 1, offBeforeCrossing ahead of the next crossing: the heater off whatever the state (forced pins stay
    /// as forced). A current conversion still on its way finishes first (its interrupt moves the state on; the next
    /// crossing's conversion then switches off and starts over: the late switch-off below).
    void beforeCrossing() {
        // a forced heat that ran out ends here, not at the peak of its current
        if(forcing() && heaterOn && Clock::now() >= forcedUntil) { releaseForce(); }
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

    /// A tip's heater circuit closed by the force: the common switch forced on (the loop holds it off otherwise) and a
    /// tip switch on (forced, or as the station keeps it).
    [[nodiscard]] bool forcedHeat() const {
        return closesHeater(forcedMask.load(std::memory_order_relaxed), forcedValues);
    }

    [[nodiscard]] bool closesHeater(std::uint16_t mask,
                                    std::uint16_t values) const {
        auto const pins = static_cast<std::uint16_t>((idle & ~mask) | (values & mask));
        return (pins & Protocol::tipComSw) != 0 && (pins & Protocol::tipSwitches) != 0;
    }

    /// A force the station takes. Tweezers are never heated by one: an arm may have its own half-wave only (Tweezers.hpp).
    [[nodiscard]] bool forceable(std::uint16_t mask,
                                 std::uint16_t values) const {
        return !arms || !closesHeater(mask, values);
    }

    /// `mask` driven to `values` until `until` (mask 0: release). Not once the tip guard latched: the safe state stays.
    void force(std::uint16_t              mask,
               std::uint16_t              values,
               typename Clock::time_point until) {
        Kvasir::criticalSection([&] {
            if(latched()) {
                dropForce();
                return;
            }
            auto const was = forcedMask.load(std::memory_order_relaxed);
            if(mask == 0 && was == 0) { return; }   // nothing to release: the loop's burst goes on
            endLook();
            others.doubt();
            if(arms) {
                arms->restart();
                heatingArm.reset();
                writeOutputs(Protocol::tcSwitches | Protocol::tipSwitches, idle);
            }
            writeOutputs(static_cast<std::uint16_t>(was & ~mask), idle);   // released ones
            forcedValues = static_cast<std::uint16_t>(values & mask);
            forcedUntil  = until;
            forcedMask.store(mask, std::memory_order_relaxed);
            // the loop's own heating stops: the common switch off unless forced, the burst forgotten
            writeOutputs(static_cast<std::uint16_t>(Protocol::tipComSw & ~mask), 0);
            apply(clear(HW::Pin::b10{}));
            writeOutputs(mask, forcedValues);
            frame.reset();
            // the bench drives the windings now: unforced they are at 24 V
            dropCartridge();
            if((mask & Protocol::select48V) == 0) { apply(clear(HW::Pin::select_24_48{})); }
            heaterOn   = forcedHeat();
            heaterOnAt = Clock::now();
        });
    }

    /// Every forced output back to the station's own level; the loop heats again from its next PID update.
    void releaseForce() { force(0, 0, {}); }

    /// How long a forced heat may wait for the end of its half-cycle: two of 50 Hz.
    static constexpr typename Clock::duration forcedHeatOverrun{
      std::chrono::duration_cast<typename Clock::duration>(std::chrono::milliseconds{20})};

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
        writeOutputs(Protocol::tipSwitches, Protocol::tipSwitchNow(channel, frame.senseHolder()));
        apply(HW::heat<true>());
        heaterOn   = true;
        heaterOnAt = now;
    }

    static constexpr std::uint16_t switchOf(Tweezers::Arm arm) {
        return arm == Tweezers::Arm::a ? Protocol::tipSwitch(Protocol::tweezers)
                                       : Protocol::armBSwitch;
    }

    /// The tip switch closed while nothing heats: that of whatever is being read.
    static std::uint16_t atRest(Arms const& both) {
        auto const other = both.scanned();
        return other ? Protocol::tipSwitch(*other) : switchOf(both.resting());
    }

    /// The half-cycle of one arm of tweezers: its tip switch in place of arm A's until the switch-off. Tweezers::Pair has asked
    /// the guards and the transformer limit.
    void switchOnArm(Tweezers::Arm              arm,
                     typename Clock::time_point now) {
        writeOutputs(Protocol::tipSwitches, switchOf(arm));
        apply(HW::heat<true>());
        heatingArm = arm;
        heaterOn   = true;
        heaterOnAt = now;
    }

    /// Once the tip guard latched: every heater and tip switch off (the safe state every fatal path and the 1 h exit
    /// run), and no later switch-off selects the tip again; switchOn() refuses from then on - a ForceOutputs ends there
    /// too. A fault that clears by itself (Er4, Er7, Er10, Er11) keeps the tip selected: its recovery needs the thermocouple
    /// and the current. While outputs are forced, only the unforced ones of the heater circuit are switched off.
    void switchOff() {
        heatingArm.reset();
        if(latched()) {
            dropForce();
            HW::PinConfig::safeState();
            heaterOn = false;
            return;
        }
        if(forcing()) {
            auto const mine
              = static_cast<std::uint16_t>((Protocol::tipComSw | Protocol::tipSwitches)
                                           & ~forcedMask.load(std::memory_order_relaxed));
            writeOutputs(mine, idle);
            apply(clear(HW::Pin::b10{}));
            heaterOn = forcedHeat();
            return;
        }
        apply(HW::heat<false>());
        writeOutputs(Protocol::tipSwitches, arms ? atRest(*arms) : others.atRest(channel));
        heaterOn = false;
    }

    /// A tip guard fault, just now: off at once, from the ADC interrupt - not when the main loop comes round.
    void tripOff() {
        endLook();
        switchOff();
        frame.reset();
    }

    /// The sum of 16 samples this close to its end (65520) holds clipped ones: 0.07 A below it.
    static constexpr std::uint16_t currentAtTheEnd{65'400};

    /// A heated half-cycle's current for the Telemetry and the 1 Hz report, `amps` its size, `val` the conversion.
    void notePeak(std::size_t   arm,
                  MilliAmps     amps,
                  std::uint16_t val,
                  std::int32_t  zero) {
        auto& w = window.heat[arm];
        if(w.halfCycles != 0xFF) {
            w.sum += amps;
            ++w.halfCycles;
            w.clipped = w.clipped || val >= currentAtTheEnd;
        }
        ++peaks_;
        peakSum_ += amps;
        peakMax_           = std::max(peakMax_, amps);
        auto&      h       = heatedCurrent_[ZCD::edge ? 0 : 1];
        auto const flowing = val < zero ? -amps : amps;
        ++h.samples;
        h.sum += flowing;
        if(amps > std::max(h.extreme, -h.extreme)) { h.extreme = flowing; }
    }

    /// A heated half-cycle for the 1 Hz report.
    void countHeated(bool positive) {
        if(positive) {
            ++heatedPositive_;
            ++heatedNet_;
        } else {
            ++heatedNegative_;
            --heatedNet_;
        }
    }

    /// A crossing's conversion with tweezers selected (Tweezers.hpp): arm A's temperature is the reading everything else shows.
    void armsConversion(Arms&                      both,
                        typename Clock::time_point now,
                        std::uint16_t              val) {
        lastTipAt_          = now;
        s                   = State::waitCurrentStart;
        bool const positive = ZCD::edge;
        bool       own      = true;
        if(forcing()) {
            // the bench drives the switches, no heat (forceable()): the reading is whatever it put on the amplifier
            lastTempVal = TipReading::temperature(val, calibration);
        } else {
            auto const arm = both.crossing(now,
                                           val,
                                           calibration,
                                           Tweezers::Scale::read(setPoint),
                                           positive,
                                           !inhibited.load(std::memory_order_relaxed),
                                           tipRemove);
            if(arm) {
                switchOnArm(*arm, now);
                countHeated(positive);
            } else if(latched()) {
                switchOff();   // the safe state
            }
            own         = both.frame.slot == 0;
            lastTempVal = Tweezers::Scale::real(both.arms[0].reading);
        }
        newTemp.store(true, std::memory_order::relaxed);

        if(own) { window.rawTemp = val; }
        if(window.samples == 0) {
            window.min        = lastTempVal;
            window.max        = lastTempVal;
            window.rawTempMin = val;
            window.rawTempMax = val;
        }
        if(window.samples == 0xFF) { return; }
        window.min = std::min(window.min, lastTempVal);
        window.max = std::max(window.max, lastTempVal);
        window.sum += lastTempVal;
        ++window.samples;
        if(heaterOn) { ++window.heated; }
    }

    /// The peak's current conversion with tweezers selected.
    void armsCurrent(Arms&                      both,
                     typename Clock::time_point now,
                     std::uint16_t              val) {
        lastCurrentVal    = val;
        window.rawCurrent = val;
        auto const arm    = heatingArm;
        if(both.current(now, val, arm, ZCD::edge)) {
            if(fault() == TipFault::stuckOn) {
                stuckOutputs_ = outputLevels();
                stuckForced_  = forcedMask.load(std::memory_order_relaxed);
            }
            switchOff();
        }
        if(arm) {
            auto const a = both.side(*arm).guard.lastHeatedCurrent();
            notePeak(Tweezers::index(*arm), a, val, both.side(*arm).guard.currentZero());
        }
        s = State::waitHeaterTurnOff;
        apply(write(regs::INPUTCTRL::MUXPOSValC::pin2));
        if(sensing) { measureAndDisableTipPosition(); }
        if(forcing() || latched()) { return; }
        writeOutputs(Protocol::tcSwitches, selectOf(both.changeover()));
        // the switch follows the thermocouple, never under current
        if(!heaterOn) { writeOutputs(Protocol::tipSwitches, atRest(both)); }
    }

    static constexpr std::uint16_t selectOf(Tweezers::Input i) {
        switch(i) {
        case Tweezers::Input::armB:     return Protocol::armBSelect;
        case Tweezers::Input::channel1: return Protocol::tcSelect(1);
        case Tweezers::Input::channel2: return Protocol::tcSelect(2);
        case Tweezers::Input::armA:     break;
        }
        return Protocol::tcSelect(Protocol::tweezers);
    }

    void adcCallback() {
        std::uint16_t const val
          = static_cast<std::uint16_t>(apply(read(regs::RESULT::result)) * AdcTiming::resultScale);
        // one clock read for the whole interrupt (each is ~50 cycles of SysTick and overrun reads)
        auto const now = Clock::now();
        ++conversions;

        if(arms && s == State::waitTemp) {
            armsConversion(*arms, now, val);
        } else if(arms && s == State::waitCurrent) {
            armsCurrent(*arms, now, val);
        } else if(s == State::waitTemp) {
            lastTipAt_           = now;
            Centi const tempVal  = TipReading::temperature(val, calibration);
            Centi const previous = haveTempRawVal ? lastTempRawVal : tempVal;
            frame.crossing();
            // forced outputs may heat without a break: every conversion counts there, as good as it is
            bool const counts = forcing() || (frame.clear() && !others.scanning());
            // in a look every reading but the first is another connector's
            bool const own = !frame.looking || (frame.reading() && !others.scanning());
            if(counts) {
                lastTempVal    = TipReading::mean(tempVal, previous);
                lastTempRawVal = tempVal;
            }
            haveTempRawVal = true;
            newTemp.store(true, std::memory_order::relaxed);
            s = State::waitCurrentStart;

            // this half-cycle's mains polarity: the zero-cross interrupt toggles it at every edge (it runs long before
            // the ~0.43 ms conversion ends)
            bool const   positive = ZCD::edge;
            std::int32_t out{};
            // 24 / 48 V only here, near the crossing and with the common switch open since the last half-cycle
            if(!forcing() && cartridge.crossing(heaterOn)) {
                if(cartridge.on48()) {
                    apply(set(HW::Pin::select_24_48{}));
                } else {
                    apply(clear(HW::Pin::select_24_48{}));
                }
            }
            if(forcing()) {
                // the bench drives the switches (ForceOutputs): no PID, no frame of heat; the guard below judges the forced
                // heater circuit
                frame.reset();
                lastOut  = 0;
                heaterOn = forcedHeat();
            } else {
                // once a frame, in integers (ApplicationConfig.hpp HeaterPid): 0.01 °C in, per mille of full power
                // out; dt from the 48 MHz ticks to ms is a shift and a 32-bit division (the Pid's duration overload)
                if(frame.reading()) {
                    lastOut   = pid.update(TipReading::count(setPoint),
                                           TipReading::count(lastTempVal),
                                           now - lastPidAt);
                    lastPidAt = now;
                    // an open input (Er10) plans no heat: the fault can clear within this frame, and a frame between two
                    // scans is no look at the others
                    frame.begin(guard.fault() == TipFault::jumping ? 0 : lastOut);
                    frame.looking = !guard.latched()
                                 && others.begin(channel,
                                                 lastOut > 0,
                                                 guard.fault() == TipFault::secondTool,
                                                 SecondTool::heatedOf(guard));
                }
                out = lastOut;
                // before the heat: never switched under current
                if(channel == 3 && !frame.looking && !heaterOn && !latched()) {
                    writeOutputs(Protocol::tipSwitches,
                                 Protocol::tipSwitchNow(channel, frame.senseHolder()));
                }
                if(frame.due(positive) && cartridge.mayHeat()) { switchOn(now); }
                // held off (the transformer limit, a guard fault): the loop starts from P again once free, no
                // integral wound up meanwhile
                if(!heatAllowed()) { pid.reset(); }
            }

            if(counts && guard.conversion(now, val, tempVal, lastTempVal, setPoint, tipRemove)) {
                tripOff();
            }
            if(frame.looking && others.overdue(channel, frame.slot)) {
                writeOutputs(Protocol::tcSwitches | Protocol::tipSwitches, idle);
            }
            if(frame.looking && others.take(channel, frame.slot, val, tempVal)
               && guard.others(now, others.seen()))
            {
                tripOff();
            }
            if(heaterOn) {
                if(!forcing()) { frame.heated(positive); }
                countHeated(positive);
            }
            // Er1 (a cold reading at full power): full = the PID asks for it and the transformer limit does not hold
            // it off (a heater held off does not warm the tip either); a forced heater is not the loop's
            if(counts
               && guard.powerUpdate(now,
                                    lastTempVal,
                                    !forcing() && out > Cartridge::fullPowerAbove(cartridge.type)
                                      && !inhibited.load(std::memory_order_relaxed)))
            {
                tripOff();
            }
            if(guard.fault() != TipFault::none || tipRemove) { dropCartridge(); }
            // out of the handle the others read open whatever is in them
            if(tipRemove) { others.doubt(); }

            if(own) { window.rawTemp = val; }
            if(window.samples == 0) {
                window.min = lastTempVal;
                window.max = lastTempVal;
                window.rawTempMin
                  = 0xFFFF;   // the first conversion that counts sets both (one in 7 at least does)
                window.rawTempMax = 0;
                window.maxStep    = Centi{};
            }
            if(window.samples != 0xFF) {   // nobody took it for 2.5 s: the window stops growing
                window.min = std::min(window.min, lastTempVal);
                window.max = std::max(window.max, lastTempVal);
                if(counts) {
                    window.rawTempMin = std::min(window.rawTempMin, val);
                    window.rawTempMax = std::max(window.rawTempMax, val);
                    window.maxStep
                      = std::max(window.maxStep, TipReading::distance(tempVal, previous));
                }
                window.sum += lastTempVal;
                ++window.samples;
                if(heaterOn) { ++window.heated; }
            }
            // last in the tip branch: heaterOn is this half-cycle's (the next conversion follows it)
            if(own) {
                stats.tip(tempVal, ZCD::edge, heaterOn, typename Stats::Ticks{Timer::count()});
            }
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
                notePeak(0, a, val, guard.currentZero());
                if(!forcing() && guard.fault() == TipFault::none && cartridge.peak(a)) {
                    // not named any more at 48 V: a current no C470 draws, off at once
                    if(cartridge.type == Cartridge::Type::unknown) { tripOff(); }
                    cartridgeChanged();
                }
            }
            s = State::waitHeaterTurnOff;
            apply(write(regs::INPUTCTRL::MUXPOSValC::pin2));
            if(sensing) { measureAndDisableTipPosition(); }
            if(frame.looking) {
                if(auto const to = others.next(channel, frame.slot)) {
                    writeOutputs(Protocol::tcSwitches, Protocol::tcSelect(*to));
                    // the heated connector is empty: the other's own switch, the common one is open in a look
                    if(others.scanning()) {
                        writeOutputs(Protocol::tipSwitches, 0);
                        writeOutputs(Protocol::tipSwitches, others.atRest(channel));
                    }
                }
            }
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
        // a ForceOutputs ends by itself (heating: beforeCrossing(), here if that did not come), and at once when the transformer is over its limit
        if(forcing()
           && (currentTime
                 >= forcedUntil + (heaterOn ? forcedHeatOverrun : typename Clock::duration{})
               || inhibited.load(std::memory_order_relaxed)))
        {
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
        auto const sense = [&]<typename Sleep, typename Remove>(Sleep, Remove) {
            auto const signals = apply(read(Sleep{}, Remove{}));
            tipSleep           = !(get<0>(signals));
            tipRemove          = !(get<1>(signals));
        };
        sensing = false;
        switch(Protocol::connector(channel)) {
        case 3:  sense(HW::Pin::Tip3Sleep{}, HW::Pin::Tip3Remove{}); break;
        case 2:  sense(HW::Pin::Tip2Sleep{}, HW::Pin::Tip2Remove{}); break;
        default: sense(HW::Pin::Tip1Sleep{}, HW::Pin::Tip1Remove{}); break;
        }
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
