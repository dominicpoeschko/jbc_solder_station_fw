#include "Application.hpp"
#include "FrontPanel.hpp"
#include "MetricUnits.hpp"
#include "remote/Remote.hpp"

#include <array>
#include <kvasir/StartUp/StartUp.hpp>
#include <string_view>

namespace {

/// Every frame of the tweezers as a trace line: the single conversions behind the arms' readings. A frame of its own: main's stack.
template<typename App>
[[gnu::noinline]] void logArmsFrame(App& app) {
    static std::uint8_t seen{};
    auto const          t = app.heaterManager.armsFrame(seen);
    if(!t) { return; }
    seen = t->number;
    UC_LOG_T("arms frame {} {} heated A {:#x} B {:#x} raw {}",
             t->number,
             t->positive ? "+" : "-",
             t->heatedA,
             t->heatedB,
             t->raw);
}

/// A tweezers' sensor answered (PulseResponse.hpp): how far a half-cycle of heat lifts its reading, healthy 4 .. 7 °C as read.
template<typename App>
[[gnu::noinline]] void logSensorAnswers(App& app) {
    static std::array<std::uint32_t, 2> seen{};
    auto const                          s = app.heaterManager.armsSensors();
    for(std::size_t i = 0; i < seen.size(); ++i) {
        if(s.tests[i] == seen[i]) { continue; }
        seen[i] = s.tests[i];
        if(seen[i] == 0) { continue; }   // unplugged
        UC_LOG_I("tweezers: arm {} sensor asked {} times, {} a half-cycle of heat",
                 i == 0 ? "A" : "B",
                 seen[i],
                 s.last[i]);
    }
}

}   // namespace

int main() {
    // the boot line (version, reset cause, what the run before ended in) came from Boot::Report before main
    auto const fuses = Kvasir::Fuses::setFuseBits(HW::fuseBits(), false);
    if(!fuses) {
        UC_LOG_E("fuse bits not written: {} (tried again at the next boot)", fuses.error());
    }
    HW::Watchdog::arm();
    Application<Clock> app;
    // the remote (tui/): the probe's duplex channel and SERCOM1's UART, served from this loop
    Remote::Station<Clock, Application<Clock>> remote{app, fuses.has_value()};
    FrontPanel<Clock, Application<Clock>>      front;

    auto next = Clock::time_point{};
    // the 1 s loop report: turns, the longest one, the ADC interrupt's worst, the transformer sensor's failed
    // transactions (notes/bench.md "The main loop's cost": how the parts of a turn were timed)
    std::uint32_t            turns{};
    typename Clock::duration longest{};
    bool                     backupFailureSaid{};   // Er9 and the current went on: said once
    std::uint32_t
      er9Reports{};   // 1 s reports since Er9 latched: the first still holds the time before it

    while(true) {
        auto const turnStart = Clock::now();
        if(turnStart >= Clock::time_point{} + timingConfig::maxRuntime) { break; }
        app.turn();
        remote.turn(app, false);
        front.turn(app, remote.tools(), remote.loudness(), false);
        // a write the NVM controller refused, retried from here: this loop calls its drivers' handlers itself and never
        // runs Startup::run<Kvasir::Hook::MainLoop>(), which is where a listed store's maintain() would run
        TempEeeprom::turn();
        Runtime::StackProtector::turn();
        Runtime::Guard::turn();   // the boot guard: a run this long is healthy
        HW::Watchdog::feed();
        auto const turnEnd = Clock::now();
        auto const took    = turnEnd - turnStart;
        remote.noteTurn(took);
        logArmsFrame(app);
        logSensorAnswers(app);
        longest = std::max(longest, took);
        ++turns;
        if(turnEnd > next) {
            using namespace sc::literals;
            next += 1s;
            auto const isr = Kvasir::criticalSection([] {
                auto const w  = AdcIsr::worst;
                AdcIsr::worst = {};
                return w;
            });
            using MetricUnits::micros;
            auto const t = app.heaterManager.takeTiming();
            UC_LOG_D(
              "heater timing: off {}..{} before the crossing ({} offs, {} crossings first); "
              "zero-cross interrupt up "
              "to {} late; late offs {}, timer misses {}",
              uc_log::metric<"offMarginMin"_sc, "heater"_sc>(micros(t.offMarginMin)),
              uc_log::metric<"offMarginMax"_sc, "heater"_sc>(micros(t.offMarginMax)),
              t.offs,
              t.crossingFirst,
              uc_log::metric<"late"_sc, "zeroCross"_sc>(
                micros(Temp_t::Timer::Ticks{t.eicLatencyMaxTicks})),
              app.heaterManager.lateSwitchOffs,
              app.heaterManager.timerMisses);
            // 64-bit averages the zero-cross interrupt writes: read with it masked (two words on the M0+)
            auto const [halfFirst, halfSecond]
              = Kvasir::criticalSection([] { return std::pair{ZCD::avgE1, ZCD::avgE2}; });
            UC_LOG_D("mains half-periods {} / {} (the zero-cross detector's averages, both edges)",
                     uc_log::metric<"halfFirst"_sc, "mains"_sc>(micros(halfFirst)),
                     uc_log::metric<"halfSecond"_sc, "mains"_sc>(micros(halfSecond)));
            UC_LOG_D(
              "loop {}, longest {}; adc isr worst: tip+pid {} current {}; 1-wire errors {}, slots "
              "restarted {} "
              "(last: part {} {})",
              uc_log::metric<"turns"_sc, "loop"_sc>(MetricUnits::perSecond(turns)),
              uc_log::metric<"longest"_sc, "loop"_sc>(micros(longest)),
              uc_log::metric<"tipPid"_sc, "adcIsr"_sc>(micros(isr[AdcIsr::tipWithPid])),
              uc_log::metric<"current"_sc, "adcIsr"_sc>(micros(isr[AdcIsr::current])),
              uc_log::metric<"errors"_sc, ""_sc, "oneWire"_sc>(app.tempSensTransformer.errors()),
              uc_log::metric<"restarts"_sc, ""_sc, "oneWire"_sc>(TempOneWire::timingFaults()),
              static_cast<unsigned>(TempOneWire::lastTimingFault().part),
              micros(TempOneWire::lastTimingFault().took));
            if(auto const trafo
               = app.tempSensTransformer.temperature()) {   // no reading: no line (no optionals)
                UC_LOG_D("transformer {}",
                         uc_log::metric<"temperature"_sc, "transformer"_sc>(*trafo));
            }
            // the heater (Temp::takeHeaterReport): the PID's terms, the mains polarities heated (the transformer's DC),
            // the current sensor's zero, how close Er2 / Er5 are (the heat owed a rise, TimingConfig.hpp)
            auto const h = app.heaterManager.takeHeaterReport();
            UC_LOG_D(
              "heater pid P {} I {} D {} out {}; heated +{} -{} half-cycles, net {}; current zero "
              "{} counts; "
              "Er2 owed {} for a rise of {} so far, Er5 owed {}; {} sensor tests; cartridge {}",
              uc_log::metric<"pidP"_sc, "heater"_sc>(h.p),
              uc_log::metric<"pidI"_sc, "heater"_sc>(h.i),
              uc_log::metric<"pidD"_sc, "heater"_sc>(h.d),
              uc_log::metric<"pidOut"_sc, "heater"_sc>(h.out),
              uc_log::metric<"heatedPositive"_sc, "heater"_sc>(MetricUnits::perSecond(h.positive)),
              uc_log::metric<"heatedNegative"_sc, "heater"_sc>(MetricUnits::perSecond(h.negative)),
              uc_log::metric<"netHalfCycles"_sc, "half-cycles"_sc, "heater"_sc>(h.net),
              uc_log::metric<"currentZero"_sc, "counts"_sc, "heater"_sc>(h.currentZero),
              uc_log::metric<"er2Owed"_sc, "heater"_sc>(Temp_t::milliAmpSeconds(h.noRiseOwed)),
              uc_log::metric<"er2Rise"_sc, "heater"_sc>(h.riseSeen),
              uc_log::metric<"er5Owed"_sc, "heater"_sc>(Temp_t::milliAmpSeconds(h.unreachedOwed)),
              uc_log::metric<"sensorTests"_sc, "tests"_sc, "heater"_sc>(h.sensorTests),
              // 0 unknown, 1 C245, 2 C470 (Cartridge.hpp)
              uc_log::metric<"cartridge"_sc, "type"_sc, "heater"_sc>(
                static_cast<std::uint32_t>(app.heaterManager.cartridgeNow().type)));
            // the last look at the other connectors (SecondTool.hpp): an empty one swings between the rails
            auto const looked = app.heaterManager.othersNow().pairs();
            UC_LOG_D("other connectors: channel {} raw {} / {}, channel {} raw {} / {}",
                     looked[0].channel,
                     looked[0].first,
                     looked[0].second,
                     looked[1].channel,
                     looked[1].first,
                     looked[1].second);
            if(auto const arms = app.heaterManager.armsNow()) {
                UC_LOG_D(
                  "tweezers: arm A {} out {}, arm B {} out {}, {} half-cycles in the wrong "
                  "half-wave",
                  uc_log::metric<"tipA"_sc, "heater"_sc>(arms->a),
                  uc_log::metric<"outA"_sc, "per mille"_sc, "heater"_sc>(arms->outA),
                  uc_log::metric<"tipB"_sc, "heater"_sc>(arms->b),
                  uc_log::metric<"outB"_sc, "per mille"_sc, "heater"_sc>(arms->outB),
                  arms->wrongHalfWaves);
            }
            if(h.peaks != 0) {   // no heated half-cycle: no current to report (no optional values)
                UC_LOG_D(
                  "heater peak current mean {} max {} over {} heated half-cycles",
                  uc_log::metric<"peakMean"_sc, "heater"_sc>(h.peakSum / std::int32_t{h.peaks}),
                  uc_log::metric<"peakMax"_sc, "heater"_sc>(h.peakMax),
                  h.peaks);
            }
            for(std::size_t i = 0; i < h.onCurrent.size(); ++i) {
                auto const& on = h.onCurrent[i];
                if(on.samples == 0) { continue; }
                UC_LOG_D("heated current in the {} half-cycles: mean {} extreme {} over {}",
                         std::string_view{i == 0 ? "positive" : "negative"},
                         on.sum / std::int32_t{on.samples},
                         on.extreme,
                         on.samples);
            }
            // the current where the heater is off, per mains polarity: a switch that does not open shows here - in
            // one polarity only for one shorted MOSFET of its pair (TipGuard Er9; plans/jbc_stuck_switch)
            if(auto const& [pos, neg] = h.offCurrent; pos.samples != 0 && neg.samples != 0) {
                UC_LOG_D(
                  "heater off current + mean {} extreme {} ({} half-cycles), - mean {} extreme {} "
                  "({})",
                  uc_log::metric<"offMeanPositive"_sc, "heater"_sc>(pos.sum
                                                                    / std::int32_t{pos.samples}),
                  uc_log::metric<"offExtremePositive"_sc, "heater"_sc>(pos.extreme),
                  pos.samples,
                  uc_log::metric<"offMeanNegative"_sc, "heater"_sc>(neg.sum
                                                                    / std::int32_t{neg.samples}),
                  uc_log::metric<"offExtremeNegative"_sc, "heater"_sc>(neg.extreme),
                  neg.samples);
                // Er9 has run the safe state (the tip switches open too): current now means the second switch conducts as well
                // - nothing is left that the firmware can open (the winding select's other side is 48 V)
                using MilliAmps          = Temp_t::MilliAmps;
                constexpr MilliAmps none = mp_units::value_cast<std::int32_t>(
                  safetyConfig::noCurrent.in(mp_units::si::milli<mp_units::si::ampere>));
                auto const flows = [&](auto const& o) {
                    auto const m = o.sum / std::int32_t{o.samples};
                    return m >= none || -m >= none;
                };
                er9Reports = app.heaterManager.fault() == TipFault::stuckOn ? er9Reports + 1 : 0;
                if(er9Reports >= 2 && !backupFailureSaid && (flows(pos) || flows(neg))) {
                    backupFailureSaid = true;
                    UC_LOG_C(
                      "Er9 and the current goes on after the safe state: + {} - {} - the tip "
                      "switch "
                      "conducts too, the "
                      "station cannot switch the heater off: pull the tip, switch the station off",
                      uc_log::metric<"backupFailPositive"_sc, "heater"_sc>(
                        pos.sum / std::int32_t{pos.samples}),
                      uc_log::metric<"backupFailNegative"_sc, "heater"_sc>(
                        neg.sum / std::int32_t{neg.samples}));
                }
            }
            turns   = 0;
            longest = {};
        }
    }
    // The ADC interrupt is what switches the heater on (Temp::adcCallback): stop it first, then
    // every output off. The zero-cross and half-cycle interrupts go on: without the pointer they no longer reach the
    // switches (until 2026-12-29 the next crossing closed the selected tip switch again, seen as out=tip3Sw1 after this).
    apply(Kvasir::Nvic::makeDisable(Kvasir::Interrupt::adc));
    AdcIsr::temp = nullptr;
    app.heaterManager.dropForce();   // a ForceOutputs ends here too: the safe state sets every pin
    Kvasir::Startup::SafeStateOf<::Startup>{}();
    UC_LOG_C("Failed...");
    while(true) {
        app.ended();
        front.turn(app, remote.tools(), remote.loudness(), true);
        remote.turn(app, true);   // the remote still sees the station, every command refused
        HW::Watchdog::feed();     // stay here showing the error: a reset would heat again
    }
}

template struct Kvasir::Startup::Start<Startup>;
