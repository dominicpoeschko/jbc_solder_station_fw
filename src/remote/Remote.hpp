#pragma once
// The station's end of the remote (tui/, jbc_tui): both links - the probe's duplex channel and
// SERCOM1's UART - served from the main loop, one report a link at a time. What goes out, by
// priority: the Ack of a command, the Tunables after a change or a Get, the Status when it changes
// (at least every StatusPeriod), the Diagnostics every diagnosticsPeriod, the Telemetry every
// telemetryPeriod. A link nobody reads drops its reports (Link.hpp); the station never waits for a
// host, and nothing a host sends can switch the heater on or reach the 1 h latch.
#include "../ApplicationConfig.hpp"
#include "../HeatedSocket.hpp"
#include "../MetricUnits.hpp"
#include "../TimingConfig.hpp"
#include "Handler.hpp"
#include "Link.hpp"

#include <algorithm>
#include <chip/PM.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <type_traits>

namespace Remote {

using ProbeLink = Link<ProbeTransport<HW::ComBackend::DuplexChannel<0>>>;
using UartLink  = Link<UartTransport<RemoteUart>>;

/// One count of a tunable gain in its SI unit; it must be the heater PID's gain unit (HeaterGainUnit).
template<typename Q>
constexpr bool countsLikeThePid(auto siUnit) {
    return Q{1, Q::reference}.template force_in<double>(siUnit).numerical_value_in(siUnit)
        == static_cast<double>(HeaterGainUnit::num) / static_cast<double>(HeaterGainUnit::den);
}

static_assert(countsLikeThePid<Protocol::Kp>(Protocol::perDegC)
                && countsLikeThePid<Protocol::Ki>(Protocol::perDegCSecond)
                && countsLikeThePid<Protocol::Kd>(Protocol::secondPerDegC),
              "the tunable gains count what the PID counts: a thousandth of a half-cycle per °C "
              "(the 0.01 of its "
              "input and output cancel), per °C s, s per °C");

/// The tunables' gains as the heater's PID counts them (its output limits are not tunable).
constexpr HeaterPid::Gains pidGains(Values const& v) {
    return {
      .kp  = raw(v.kp),
      .ki  = raw(v.ki),
      .kd  = raw(v.kd),
      .tau = static_cast<std::int32_t>(std::chrono::duration_cast<HeaterTimeUnit>(v.tau).count()),
      .outMin = heaterGains.outMin,
      .outMax = heaterGains.outMax,
    };
}

// The defaults the remote shows are the firmware's own.
static_assert([] {
    auto const g = pidGains(defaults());
    return g.kp == heaterGains.kp && g.ki == heaterGains.ki && g.kd == heaterGains.kd
        && g.tau == heaterGains.tau;
}());
static_assert(info<standby>().fallback == timingConfig::standbyTimeOut);
static_assert(info<sleepDelay>().fallback == timingConfig::sleepTimeOut);

inline Protocol::ResetCause resetCause() {
    using C = Kvasir::PM::ResetCause;
    switch(Kvasir::PM::resetCause()) {
    case C::por:   return Protocol::ResetCause::por;
    case C::bod12: return Protocol::ResetCause::bod12;
    case C::bod33: return Protocol::ResetCause::bod33;
    case C::ext:   return Protocol::ResetCause::ext;
    case C::wdt:   return Protocol::ResetCause::wdt;
    case C::syst:  return Protocol::ResetCause::syst;
    default:       return Protocol::ResetCause::unknown;
    }
}

template<typename Clock, typename App>
class Station {
public:
    static constexpr auto telemetryPeriod   = std::chrono::milliseconds{100};
    static constexpr auto statusPeriod      = std::chrono::seconds{1};
    static constexpr auto diagnosticsPeriod = std::chrono::seconds{1};

    /// Takes what the EEPROM emulation holds (Application took the solder temperature from it already).
    Station(App& app,
            bool fusesOk)
      : values_{sanitized(TempEeeprom::value().values)}
      , fusesOk_{fusesOk}
      , resetCause_{resetCause()} {
        apply(app, false);
        // the calibration record: a valid one is used from the first conversion on (Temp starts with the defaults)
        app.heaterManager.setCalibration(calibration().value);
    }

    /// One main-loop turn. `latched`: main() left its loop at maxRuntime - commands are refused.
    void turn(App& app,
              bool latched) {
        auto const now = Clock::now();
        latched_ = latched || app.state() == static_cast<std::size_t>(Protocol::State::shutdown);
        if(latched_ && app.heaterManager.forcing()) { app.heaterManager.releaseForce(); }

        // the knob commits the solder temperature too: the remote shows what is in use
        if(app.solderTemp_ != values_.solder) {
            values_.solder = app.solderTemp_;
            pending_ |= wantTunables;
        }

        if(app.soundKey_) {   // the long press: off, or as loud as before
            app.soundKey_ = false;
            loudBefore_   = values_.sound != Protocol::silent ? values_.sound : loudBefore_;
            values_.sound = values_.sound == Protocol::silent ? loudBefore_ : Protocol::silent;
            TempEeeprom::value().values.sound = values_.sound;
            TempEeeprom::writeValue();   // a refusal is retried from main's loop
            pending_ |= wantTunables;
        }

        serve(probe_, app);
        serve(uart_, app);
        if(app.heaterManager.askJ9Again()) { select(app, Protocol::tweezers); }
        // a refused calibration write is retried here (TempEeeprom's from main's loop)
        CalEeprom::turn();

        // at most one heavy step a turn - the telemetry window, or one link's report (~80-90 us each, sanitize):
        // the heater's switch-off 600 us before the crossing is polled from this loop (Temp::turn), and a turn that
        // did all three plus the ADC interrupt took 660 us (loop report, 2026-11-06)
        bool heavy = false;
        if(now >= nextTelemetry_) {
            using namespace sc::literals;
            heavy          = true;
            nextTelemetry_ = now + telemetryPeriod;
            auto const w   = app.heaterManager.take();
            telemetry_     = telemetry(app, w);
            pending_ |= wantTelemetry;
            takeTools(app);
            // raw: the single tip conversions of the window (16 samples summed), step: the largest jump between two
            // in a row in °C - a reading that alternates with the mains polarity shows here (TipGuard Er10)
            UC_LOG_T("tip {} set {} duty {}/{} raw {}..{} step {}",
                     uc_log::metric<"tip"_sc, "heater"_sc>(telemetry_.tip),
                     uc_log::metric<"setpoint"_sc, "heater"_sc>(telemetry_.setpoint),
                     uc_log::metric<"heated"_sc, ""_sc, "heater"_sc>(telemetry_.heatedCycles),
                     telemetry_.halfCycles,
                     uc_log::metric<"rawMin"_sc, ""_sc, "heater"_sc>(w.rawTempMin),
                     uc_log::metric<"rawMax"_sc, ""_sc, "heater"_sc>(w.rawTempMax),
                     uc_log::metric<"step"_sc, "heater"_sc>(w.maxStep));
        }
        // built every turn, but the clocks and the pins only for one that goes out: a duration_cast of the 48 MHz
        // tick count is a 64-bit division (__udivmoddi4, no divider on the M0+), two of them every turn cost ~19 %
        // of the loop's time (profile, 2026-11-06)
        auto s = status(app);
        if(!sameStatus(s, status_) || now >= nextStatus_) {
            stamp(s, app, now);
            status_     = s;
            nextStatus_ = now + statusPeriod;
            pending_ |= wantStatus;
        }
        if(now >= nextDiagnostics_) {
            nextDiagnostics_ = now + diagnosticsPeriod;
            pending_ |= wantDiagnostics | wantTools;
            // the tip's 1 Hz metrics, one line a turn from the next turn on (logTip)
            tipStats_ = app.heaterManager.takeStats();
            tipLines_ = tipLineCount;
        }
        // what came up this turn goes to both links
        probe_.want |= pending_;
        uart_.want |= pending_;
        pending_ = 0;
        if(!heavy) {
            // the links take turns; each still has thousands of chances a second for its ~15 reports
            sendProbeNext_ = !sendProbeNext_;
            if(sendProbeNext_) {
                send(probe_, app);
            } else {
                send(uart_, app);
            }
            if(tipLines_ != 0) { logTip(app); }
        }
    }

    /// What is plugged in, for the front (10 Hz), and how loud it may be.
    [[nodiscard]] Protocol::Tools const& tools() const { return tools_; }

    [[nodiscard]] Protocol::Loudness loudness() const { return values_.sound; }

    /// The main loop's turn time, for Diagnostics: kept in clock ticks, made microseconds only for the report.
    void noteTurn(typename Clock::duration d) { maxTurn_ = std::max(maxTurn_, d); }

private:
    enum Want : std::uint8_t {
        wantAck         = 1U << 0,
        wantTunables    = 1U << 1,
        wantStatus      = 1U << 2,
        wantDiagnostics = 1U << 3,
        wantCalibration = 1U << 4,
        wantTools       = 1U << 5,
        wantTelemetry   = 1U << 6,
    };

    /// The tip's 1 Hz metric lines (kvasir-bench metrics.md), one a turn: the calibration in use, the polarity offset
    /// and the after-heat offset (TipStats.hpp; each line only when its classes had conversions - no optional values),
    /// the ADC results' latest times. Read them with `kvasir_bench.py metrics <build> <target> --name ...`.
    static constexpr std::uint8_t tipLineCount = 4;

    void logTip(App& app) {
        using namespace sc::literals;
        using Stats      = std::remove_cvref_t<decltype(tipStats_)>;
        auto const& t    = tipStats_;
        auto const  line = tipLines_--;
        if(line == 4) {
            auto const& cal = app.heaterManager.calibration;
            auto const  q15
              = std::uint32_t{cal.perCount.numerical_value_in(TipReading::centiDegCQ15)};
            // 2^-15 of 0.01 °C a count as µ°C a count, rounded: q15 x 10^4 / 2^15
            mp_units::quantity<mp_units::si::micro<mp_units::si::degree_Celsius>,
                               std::uint32_t> const gain{
              (q15 * 10'000U + (1U << 14U)) >> 15U,
              mp_units::si::micro<mp_units::si::degree_Celsius>};
            UC_LOG_D(
              "tip calibration: {} a count ({} / 2^15 of 0.01 °C), offset {}, calibrated {}",
              uc_log::metric<"gain"_sc, "tip"_sc>(gain),
              q15,
              uc_log::metric<"offset"_sc, "tip"_sc>(cal.offset),
              uc_log::metric<"calibrated"_sc, ""_sc, "tip"_sc>(calibration().calibrated ? 1U : 0U));
        } else if(line == 3) {
            if(t.unheatedFirst.n == 0 || t.unheatedSecond.n == 0) { return; }
            UC_LOG_D(
              "tip by polarity after unheated half-cycles: first minus second edge {} ({} / {} "
              "conversions)",
              uc_log::metric<"polarity"_sc, "tip"_sc>(Stats::mean(t.unheatedFirst)
                                                      - Stats::mean(t.unheatedSecond)),
              t.unheatedFirst.n,
              t.unheatedSecond.n);
        } else if(line == 2) {
            auto const unheated = static_cast<std::int32_t>(t.unheatedFirst.n + t.unheatedSecond.n);
            if(t.afterHeated.n == 0 || unheated == 0) { return; }
            auto const unheatedMean = TipReading::centi(
              TipReading::count(t.unheatedFirst.sum + t.unheatedSecond.sum) / unheated);
            UC_LOG_D(
              "tip after heated half-cycles: {} over the unheated mean ({} / {} conversions)",
              uc_log::metric<"afterHeat"_sc, "tip"_sc>(Stats::mean(t.afterHeated) - unheatedMean),
              t.afterHeated.n,
              unheated);
        } else {
            if(t.unheatedFirst.n + t.unheatedSecond.n + t.afterHeated.n == 0) { return; }
            UC_LOG_D(
              "adc results this second, latest: tip {} after the crossing, current {} after the "
              "peak",
              uc_log::metric<"tipAfterCrossing"_sc, "adc"_sc>(MetricUnits::micros(t.tipLatest)),
              uc_log::metric<"currentAfterPeak"_sc, "adc"_sc>(
                MetricUnits::micros(t.currentLatest)));
        }
    }

    /// The calibration record as the station uses it: a valid one, else the defaults (TipReading::valid).
    static Protocol::TipCalibration calibration() {
        auto const& r     = CalEeprom::value();
        bool const  valid = r.calibrated == 1 && TipReading::valid(r.calibration);
        return {.value      = valid ? r.calibration : TipReading::defaultCalibration,
                .calibrated = valid,
                .pending    = CalEeprom::pending()};
    }

    /// To 0.1 °C, rounded half away from zero (10 Hz, the main loop: a division is fine here).
    static Protocol::DeciDegC deci(TipReading::Centi c) {
        auto const v = TipReading::count(c);
        return {static_cast<std::int16_t>((v >= 0 ? v + 5 : v - 5) / 10), Protocol::deciDegC};
    }

    /// A link, what it still has to send, and the answer to its last command.
    template<typename L>
    struct Side {
        L             link{};
        std::uint8_t  want{};
        Protocol::Ack ack{};
    };

    template<typename L>
    void serve(Side<L>& side,
               App&     app) {
        auto const command = side.link.receive();
        if(!command) { return; }
        auto out = handle(*command, values_, latched_);
        side.want |= wantAck;
        if(out.store) {
            TempEeeprom::value().values = values_;
            // a refusal stays pending and is retried by TempEeeprom::turn() in main's loop
            if(!TempEeeprom::writeValue()) { out.ack.code = Protocol::Ack::Code::storePending; }
            pending_ |= wantTunables;
        }
        side.ack = out.ack;
        if(out.sendAll) {
            side.want |= wantTunables | wantStatus | wantDiagnostics | wantCalibration | wantTools;
            return;
        }
        if(out.calibrate) {
            app.heaterManager.setCalibration(out.calibration);
            CalEeprom::value() = StoredCalibration{.calibrated = 1, .calibration = out.calibration};
            // a refusal stays pending and is retried by CalEeprom::turn() in turn()
            if(!CalEeprom::writeValue()) { side.ack.code = Protocol::Ack::Code::storePending; }
            UC_LOG_W(
              "tip calibration set by the remote: {} / 2^15 0.01 °C a count, offset {} 0.01 °C",
              out.calibration.perCount.numerical_value_in(TipReading::centiDegCQ15),
              out.calibration.offset.numerical_value_in(TipReading::centiDegC));
            pending_ |= wantCalibration;
        }
        if(out.force) {
            // the transformer over its limit: nothing forced (Temp::turn would release it at once); tweezers: no heat by hand
            if(out.forceMask != 0
               && (app.heaterManager.inhibited.load(std::memory_order_relaxed)
                   || !app.heaterManager.forceable(out.forceMask, out.forceValues)))
            {
                side.ack.code = Protocol::Ack::Code::refused;
            } else {
                app.heaterManager.force(out.forceMask,
                                        out.forceValues,
                                        Clock::now() + out.forceHold);
                UC_LOG_W("outputs forced by the remote: mask {:#x} values {:#x} for {} ms",
                         out.forceMask,
                         out.forceValues,
                         out.forceHold.count());
            }
            pending_ |= wantStatus;
        }
        if(out.clearCounters) {
            probe_.link.clearCounters();
            uart_.link.clearCounters();
            maxTurn_ = {};
        }
        if(out.changed) {
            apply(app, out.solderChanged);
            pending_ |= wantTunables;
        }
    }

    void apply(App& app,
               bool solderChanged) {
        if(solderChanged) { app.setSolderTemp(values_.solder); }
        app.setSleepTemp(values_.sleep);
        app.setTimeouts(values_.standby, values_.sleepDelay);
        if(gainsOf(values_) != gainsOf(applied_)) { app.heaterManager.setGains(pidGains(values_)); }
        if(values_.channel != applied_.channel) {
            // J9 as it was found, or as tweezers until its readings say what is in it (J9Tool.hpp)
            auto const wanted = Protocol::channelNumber(values_.channel);
            auto const now    = app.heaterManager.channel;
            select(app,
                   Protocol::connector(wanted) != 3 ? wanted
                   : Protocol::connector(now) == 3  ? now
                                                    : Protocol::tweezers);
        }
        applied_ = values_;
    }

    /// Another connector heats from now on; what the station chose itself shows in the tunable too.
    void select(App&         app,
                std::uint8_t channel) {
        auto const was = app.heaterManager.channel;
        app.heaterManager.setChannel(channel);
        auto const now   = app.heaterManager.channel;   // latched: the old one
        values_.channel  = Protocol::Channel{now, mp_units::one};
        applied_.channel = values_.channel;
        pending_ |= wantTunables;
        if(now == was) { return; }
        if(Protocol::connector(now) != Protocol::connector(was)) {
            heated_.forget();
            heatedB_.forget();
        }
        UC_LOG_I("channel {} selected: heater off, 24 V until its cartridge is named", now);
    }

    /// The connector follows the tool (10 Hz): J9 to the loop for what is in it; an empty one to the only other tool.
    void followTool(App&                   app,
                    J9Tool::Kind           kind,
                    Protocol::Tools const& t) {
        // the tip out of its handle, in the changer: its connector reads empty, but the tool is still there
        if(latched_ || app.heaterManager.forcing() || app.heaterManager.tipRemove) { return; }
        if(t.selected == Protocol::tweezers && kind == J9Tool::Kind::oneTip) {
            UC_LOG_I("one tip in channel 3");
            select(app, 3);
            return;
        }
        // one arm of tweezers in J9 is a tool in J9
        if(t.selected == Protocol::tweezers && t.armB == Protocol::Socket::tool) { return; }
        auto const own = Protocol::connector(t.selected);
        auto const to  = Protocol::onlyOther(t.sockets, own);
        if(to == own) { return; }
        UC_LOG_I("channel {} is empty, a tool in channel {}", own, to);
        select(app, to == 3 ? Protocol::tweezers : to);
    }

    static auto gainsOf(Values const& v) { return std::tuple{v.kp, v.ki, v.kd, v.tau}; }

    template<typename L>
    void send(Side<L>& side,
              App&     app) {
        auto& link = side.link;
        if(side.want == 0 || !link.ready()) { return; }
        auto const next
          = static_cast<std::uint8_t>(side.want & -side.want);   // lowest bit: highest priority
        side.want = static_cast<std::uint8_t>(side.want & ~next);
        switch(next) {
        case wantAck: link.send(Protocol::Report{side.ack}); break;
        case wantTunables:
            link.send(Protocol::Report{
              Protocol::Tunables{values_, TempEeeprom::value().values}
            });
            break;
        case wantStatus:      link.send(Protocol::Report{status_}); break;
        case wantDiagnostics: link.send(Protocol::Report{diagnostics(app)}); break;
        case wantCalibration: link.send(Protocol::Report{calibration()}); break;
        case wantTools:       link.send(Protocol::Report{tools_}); break;
        default:              link.send(Protocol::Report{telemetry_}); break;
        }
    }

    template<typename Window>
    Protocol::Telemetry telemetry(App&          app,
                                  Window const& w) {
        auto const                    n = w.samples;
        std::optional<Protocol::ArmB> armB{};
        if(w.armB) {
            armB = Protocol::ArmB{.tip     = deci(w.armB->reading),
                                  .pid     = w.armB->pidOut,
                                  .current = heatCurrent(w.heat[1])};
        }
        return Protocol::Telemetry{
          .tip          = n == 0 ? deci(app.heaterManager.temp())
                                 : deci(TipReading::centi(TipReading::count(w.sum) / n)),
          .tipMin       = n == 0 ? deci(app.heaterManager.temp()) : deci(w.min),
          .tipMax       = n == 0 ? deci(app.heaterManager.temp()) : deci(w.max),
          .setpoint     = deci(w.setPoint),
          .rawTemp      = w.rawTemp,
          .rawCurrent   = w.rawCurrent,
          .pid          = w.pidOut,
          .halfCycles   = n,
          .heatedCycles = w.heated,
          .current      = heatCurrent(w.heat[0]),
          .armB         = armB,
        };
    }

    template<typename Heat>
    static Protocol::HeatCurrent heatCurrent(Heat const& h) {
        if(h.halfCycles == 0) { return {}; }
        return {.peak       = milliAmps16(h.sum / std::int32_t{h.halfCycles}),
                .halfCycles = h.halfCycles,
                .clipped    = h.clipped};
    }

    /// Every telemetryPeriod: HeatedSocket counts its calls. A frame of its own, gone before the turn's deeper calls: inlined it
    /// stays on the main loop's stack for good.
    [[gnu::noinline]] void takeTools(App& app) {
        auto const now = app.heaterManager.toolsNow();
        auto const sel = Protocol::channelNumber(applied_.channel);
        bool const two = sel == Protocol::tweezers;
        heated_.update(now.openA);
        heatedB_.update(now.openB);
        Protocol::Tools t{};
        t.selected = sel;
        for(std::uint8_t c = 1; c <= Protocol::channels; ++c) {
            bool const own    = c == Protocol::connector(sel);
            t.sockets[c - 1U] = own ? heated_.state() : now.others.socket(c);
            if(!own && t.sockets[c - 1U] == Protocol::Socket::tool) {
                t.readings[c - 1U] = deci(now.others.reading(c));
            }
        }
        if(two) { t.armB = heatedB_.state(); }
        t.type     = !two                               ? now.cartridge.type
                   : now.kind == J9Tool::Kind::tweezers ? Cartridge::Type::c120
                                                        : Cartridge::Type::unknown;
        t.supply48 = now.on48;
        if(!two && t.type != Cartridge::Type::unknown) {
            t.namedBy = milliAmps16(now.cartridge.namedBy);
        }
        if(!sameTools(t, tools_)) { pending_ |= wantTools; }
        tools_ = t;
        followTool(app, now.kind, t);
    }

    /// A change worth a report of its own; the readings go with the 1 Hz one.
    static bool sameTools(Protocol::Tools const& a,
                          Protocol::Tools const& b) {
        return a.selected == b.selected && a.sockets == b.sockets && a.armB == b.armB
            && a.type == b.type && a.supply48 == b.supply48;
    }

    /// What sameStatus() compares; stamp() adds the clocks and the pins of one that is sent.
    Protocol::Status status(App& app) const {
        auto const&  t     = app.heaterManager;
        std::uint8_t flags = 0;
        if(t.heaterOn) { flags |= Protocol::Flag::heaterOn; }
        if(t.tipSleep) { flags |= Protocol::Flag::tipInSleep; }
        if(t.tipRemove) { flags |= Protocol::Flag::tipRemoved; }
        if(latched_) { flags |= Protocol::Flag::latched; }
        if(App::knob(app.preSetTemp_) != app.solderTemp_) { flags |= Protocol::Flag::presetDirty; }
        if(t.latched()) {
            flags |= Protocol::Flag::tipNotHeating;
        } else if(t.fault() != TipFault::none) {
            flags |= Protocol::Flag::tipHeld;
        }
        if(t.inhibited.load(std::memory_order_relaxed)) { flags |= Protocol::Flag::transformerHot; }
        return Protocol::Status{
          .state    = static_cast<Protocol::State>(app.state()),
          .adc      = static_cast<Protocol::AdcState>(t.s),
          .flags    = flags,
          .front    = app.shown_,
          .sound    = app.sound_,
          .preset   = App::knob(app.preSetTemp_),
          .uptime   = {},
          .latchIn  = {},
          .tipFault = static_cast<std::uint8_t>(t.fault()),
          .forced   = t.forcedMask.load(std::memory_order_relaxed),
          .outputs  = 0,
        };
    }

    /// The fields of a Status that goes out and that change all the time: the clocks, the pins (SleepSw toggles every
    /// half-cycle).
    void stamp(Protocol::Status&          s,
               App&                       app,
               typename Clock::time_point now) const {
        auto const uptime = now - typename Clock::time_point{};
        auto const left   = timingConfig::maxRuntime - uptime;
        s.uptime          = std::chrono::duration_cast<Protocol::Uptime>(uptime);
        s.latchIn         = latched_ || left.count() <= 0
                            ? Protocol::Seconds32{}
                            : std::chrono::duration_cast<Protocol::Seconds32>(left);
        s.outputs         = app.heaterManager.outputLevels();
    }

    /// A Status goes out at once when one of these changes. Not the clocks, the pins, nor the ADC's cycle: it moves
    /// through four states every half-cycle and sent a Status every few milliseconds (~200 a second, most of the
    /// links' bytes and their CRCs) - every Status still carries it.
    static bool sameStatus(Protocol::Status const& a,
                           Protocol::Status const& b) {
        return a.state == b.state && a.flags == b.flags && a.front == b.front && a.sound == b.sound
            && a.preset == b.preset && a.tipFault == b.tipFault && a.forced == b.forced;
    }

    /// mA (TipGuard's 32 bits) as the wire's 16, clamped (the sensor gives +-20 A).
    template<typename Current>
    static Protocol::MilliAmps16 milliAmps16(Current c) {
        constexpr auto mA = mp_units::si::milli<mp_units::si::ampere>;
        auto const     v  = std::clamp<std::int32_t>(c.numerical_value_in(mA), -32'768, 32'767);
        return Protocol::MilliAmps16{static_cast<std::int16_t>(v), mA};
    }

    /// The last second's off current per polarity (Temp::lastOffCurrent) as the wire has it.
    template<typename Off>
    static std::array<Protocol::OffCurrent,
                      2>
    offCurrent(std::array<Off,
                          2> const& off) {
        std::array<Protocol::OffCurrent, 2> r{};
        for(std::size_t i = 0; i < off.size(); ++i) {
            auto const n = off[i].samples;
            if(n == 0) { continue; }
            r[i] = Protocol::OffCurrent{
              .mean       = milliAmps16(off[i].sum / std::int32_t{n}),
              .extreme    = milliAmps16(off[i].extreme),
              .halfCycles = static_cast<std::uint8_t>(std::min<std::uint16_t>(n, 0xFF)),
            };
        }
        return r;
    }

    /// What Er9 tripped on, while it holds (it latches).
    static std::optional<Protocol::StuckSwitch> stuck(App& app) {
        auto const& h = app.heaterManager;
        if(h.fault() != TipFault::stuckOn) { return std::nullopt; }
        auto const s     = h.faultGuard().stuckSwitch();
        auto const small = [](std::uint32_t n) {
            return static_cast<std::uint8_t>(std::min<std::uint32_t>(n, 0xFF));
        };
        return Protocol::StuckSwitch{
          .current     = milliAmps16(s.current),
          .positive    = s.positive,
          .runPositive = small(s.runPositive),
          .runNegative = small(s.runNegative),
          .outputs     = h.stuckOutputs(),
          .forced      = h.stuckForced(),
        };
    }

    Protocol::Diagnostics diagnostics(App& app) const {
        auto const us = [](auto d) {
            return Protocol::Micros16{static_cast<std::uint16_t>(std::min<std::int64_t>(
              std::chrono::duration_cast<std::chrono::microseconds>(d).count(),
              0xFFFF))};
        };
        std::optional<Protocol::DeciDegC> trafo;
        if(auto const t = app.tempSensTransformer.temperature()) {
            // m°C to 0.1 °C: the number divided, an integer division by 100 (value_cast would refuse the narrowing)
            trafo
              = Protocol::DeciDegC{static_cast<std::int16_t>(t->numerical_value_in(t->unit) / 100),
                                   Protocol::deciDegC};
        }
        // 64-bit averages the zero-cross interrupt writes: read with it masked (two words on the M0+)
        auto const [halfFirst, halfSecond]
          = Kvasir::criticalSection([] { return std::pair{ZCD::avgE1, ZCD::avgE2}; });
        return Protocol::Diagnostics{
          .mainsHalfPeriod = {us(halfFirst), us(halfSecond)},
          .transformer     = trafo,
          .resetCause      = resetCause_,
          .fusesOk         = fusesOk_,
          .eepromPending   = TempEeeprom::pending(),
          .eeprom          = TempEeeprom::value().values.solder,
          .maxTurn         = std::chrono::duration_cast<Protocol::Micros32>(maxTurn_),
          .adcConversions  = app.heaterManager.conversions,
          .probe           = probe_.link.counters(),
          .uart            = uart_.link.counters(),
          .offCurrent      = offCurrent(app.heaterManager.lastOffCurrent()),
          .stuck           = stuck(app),
        };
    }

    Side<ProbeLink>          probe_{};
    Side<UartLink>           uart_{};
    Values                   values_{defaults()};
    Values                   applied_{defaults()};
    Protocol::Loudness       loudBefore_{Protocol::loudest};   // the long press brings it back
    Protocol::Telemetry      telemetry_{};
    Protocol::Status         status_{};
    Protocol::Tools          tools_{};
    HeatedSocket             heated_{};   // the one tip's or arm A's
    HeatedSocket             heatedB_{};
    bool                     fusesOk_;
    Protocol::ResetCause     resetCause_;
    bool                     latched_{};
    std::uint8_t             pending_{wantTunables
                                      | wantCalibration};   // the station says what it uses at boot
    typename Clock::duration maxTurn_{};
    bool                     sendProbeNext_{};
    Temp_t::Stats            tipStats_{};
    std::uint8_t             tipLines_{};

    typename Clock::time_point nextTelemetry_{};
    typename Clock::time_point nextStatus_{};
    typename Clock::time_point nextDiagnostics_{};
};

}   // namespace Remote
