#include "Application.hpp"
#include "MetricUnits.hpp"
#include "remote/Remote.hpp"

#include <kvasir/StartUp/StartUp.hpp>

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
        // a write the NVM controller refused, retried from here: this loop calls its drivers' handlers itself and never
        // runs Startup::run<Kvasir::Hook::MainLoop>(), which is where a listed store's maintain() would run
        TempEeeprom::turn();
        Runtime::StackProtector::turn();
        Runtime::Guard::turn();   // the boot guard: a run this long is healthy
        HW::Watchdog::feed();
        auto const turnEnd = Clock::now();
        auto const took    = turnEnd - turnStart;
        remote.noteTurn(took);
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
              "Er2 owed {} for a rise of {} so far, Er5 owed {}; PTC seen {}",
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
              uc_log::metric<"ptcSeen"_sc, "flag"_sc, "heater"_sc>(h.ptcSeen ? 1U : 0U));
            if(h.peaks != 0) {   // no heated half-cycle: no current to report (no optional values)
                UC_LOG_D(
                  "heater peak current mean {} max {} over {} heated half-cycles",
                  uc_log::metric<"peakMean"_sc, "heater"_sc>(h.peakSum / std::int32_t{h.peaks}),
                  uc_log::metric<"peakMax"_sc, "heater"_sc>(h.peakMax),
                  h.peaks);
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
                // Er9 has run the safe state (TIP1_SW open too): current now means the second switch conducts as well
                // - nothing is left that the firmware can open (the winding select's other side is 48 V)
                using MilliAmps          = Temp_t::MilliAmps;
                constexpr MilliAmps none = mp_units::value_cast<std::int32_t>(
                  safetyConfig::noCurrent.in(mp_units::si::milli<mp_units::si::ampere>));
                auto const flows = [&](auto const& o) {
                    auto const m = o.sum / std::int32_t{o.samples};
                    return m >= none || -m >= none;
                };
                er9Reports
                  = app.heaterManager.guard.fault() == TipFault::stuckOn ? er9Reports + 1 : 0;
                if(er9Reports >= 2 && !backupFailureSaid && (flows(pos) || flows(neg))) {
                    backupFailureSaid = true;
                    UC_LOG_C(
                      "Er9 and the current goes on after the safe state: + {} - {} - TIP1_SW "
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
    // every output off.
    apply(Kvasir::Nvic::makeDisable(Kvasir::Interrupt::adc));
    app.heaterManager.dropForce();   // a ForceOutputs ends here too: the safe state sets every pin
    Kvasir::Startup::SafeStateOf<::Startup>{}();
    UC_LOG_C("Failed...");
    while(true) {
        app.fault();
        remote.turn(app, true);   // the remote still sees the station, every command refused
        HW::Watchdog::feed();     // stay here showing the error: a reset would heat again
    }
}

template struct Kvasir::Startup::Start<Startup>;
