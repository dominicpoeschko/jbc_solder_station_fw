// jbc_fake: a stand-in for the station on a unix socket, for running jbc_tui without hardware. It
// is the firmware's command handler (remote/Handler.hpp) and report schedule behind a socket that
// behaves like uc_log_printer's duplex.0.sock; the station around it is a simulation: a tip that
// heats with the heated half-cycles of a 50 Hz mains and cools to 25 °C, a PD loop like Temp's
// (updated every ten half-cycles, its heat spread over them as the firmware's delivery: a Status for every change of
// the heater flag, as often as the station sends them), the Sleep/Solder states and the latch. The tip is measured as
// the firmware does: its count (the uncalibrated scale, 0.01115 °C a count) through the calibration in use
// (SetCalibration, kept in its own "flash" across a reset like the firmware's record), and the loop regulates on that
// reading. The heater current at each half-cycle's peak is the ACS725's (U18) sign and scale, a ForceOutputs drives
// the simulated switches (common + tip 1 closed heats), and the tip guard's Er9 (a switch that does not open) trips
// as the firmware's: 3 unheated half-cycles with current in a row, overall or of one polarity.
//
//   jbc_fake <socket> [latch=SECONDS (3600)] [fast=FACTOR (1)] [stuck=FET[,FET]] [leak=FET] [status=HZ]
//
// status=100: a Status every half-cycle - the station's worst case (its heater flag flips with each half-cycle when the
// delivery interleaves heat at about half duty), for measuring a host against it; without it, on every change and at
// least once a second, as the firmware.
// stuck=Q9|Q10 (COMMON_SW), Q13|Q14 (TIP1_SW), common|tip1 (both FETs of one), or two of them (stuck=Q10,Q14): those
// MOSFETs shorted from 1 s after boot (a cartridge plugged in then) - one FET conducts in one mains polarity (the
// other's body diode), so Er9 trips on it within 3 half-cycles of that polarity; with Q10 and Q14 both, the current
// goes on after Er9's safe state opened both switches (the backup fails too). leak=FET: the same FET conducts 0.8 A in every other half-cycle of its
// polarity only - never 3 in a row, no Er9: a switch starting to leak. Every ForceOutputs received and every hold that
// ran out is printed ("force mask=0x.. values=0x.. hold=MS seq=N", "force released: hold over").
//
// SIGUSR1 puts the iron into its holder and takes it out again (Sleep <-> Solder); SIGUSR2 resets
// the station (uptime from 0, the tunables back to what its "flash" holds - StoreTunables writes
// it, a solder temperature change too). One client at a time, as the printer. `fast` runs the
// simulation that many times faster than the wall clock.
#include "Frames.hpp"
#include "remote/Handler.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <optional>
#include <poll.h>
#include <string>
#include <string_view>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

std::sig_atomic_t volatile holderToggles = 0;
std::sig_atomic_t volatile resets        = 0;
std::sig_atomic_t volatile quit          = 0;

/// The station: its state, its tip and its loop, one mains half-cycle (10 ms) a step.
struct Station {
    Remote::Values  values{Remote::defaults()};
    Protocol::State state{Protocol::State::sleep};
    bool            inHolder{false};
    double          tip{25.0};
    double          setpoint{};
    double          pidOut{};
    double          lastTip{25.0};
    double          derivative{};
    double delivered{};   // the spread delivery's account: a half-cycle heats once it reaches 1
    int    burstLeft{};
    bool   heaterOn{};
    std::uint32_t halfCycles{};   // since boot: the station's clock, 10 ms each
    std::uint32_t lastHandlingAt{};
    std::uint32_t enteredSleepAt{};
    std::uint32_t latchAt{360'000};
    std::uint32_t conversions{};
    // a ForceOutputs: drives the simulated switches until its hold ran out, as the firmware's Temp::force
    std::uint16_t           forced{};
    std::uint16_t           forcedValues{};
    std::uint32_t           forcedUntil{};
    bool                    holdOver{};   // the last force ran out by itself (main prints it)
    TipReading::Calibration calibration{TipReading::defaultCalibration};

    // the heater current (U18 ACS725, plans/jbc_stuck_switch): signed as the sensor, positive from IP+ (TIP_COM) to
    // IP-. A closed circuit draws heatAmps at the peak, its sign the mains polarity's - a "positive" half-cycle gives
    // a negative current, as the station showed with Q10 shorted (-12.2 A in the positive half-cycles)
    static constexpr double heatAmps  = 12.2;
    static constexpr double leakAmps  = 0.8;
    static constexpr double noiseAmps = 0.004;
    static constexpr double rawZero   = 1.65 * 65520.0 / 2.5;   // VCC x 0.5 on the 16-bit scale
    static constexpr double rawPerAmp
      = 0.066 * 65520.0 / 2.5;   // TimingConfig.hpp currentRawPerAmp
    enum class Fet : std::uint8_t { none, q9, q10, q13, q14, common, tip1 };
    std::vector<Fet>             stuckFets;
    Fet                          leakFet{Fet::none};
    std::uint32_t                faultFrom{100};   // the cartridge "plugged in" 1 s after boot
    double                       current{};        // this half-cycle's peak, A
    std::uint16_t                rawCurrent{static_cast<std::uint16_t>(rawZero)};
    std::array<std::uint32_t, 2> leakCount{};   // half-cycles of each polarity a leak has seen
    // the tip guard (Er9 only): unheated half-cycles with current in a row, overall and per polarity
    std::uint8_t                         tipFault{};
    std::uint32_t                        runAll{};
    std::array<std::uint32_t, 2>         run{};
    std::optional<Protocol::StuckSwitch> stuck;

    // the off current of the last second, per polarity ([0] positive): what the firmware's Diagnostics carries
    struct OffWindow {
        double        sum{};
        double        extreme{};
        std::uint32_t n{};
    };

    std::array<OffWindow, 2>            offWindow{};
    std::array<Protocol::OffCurrent, 2> offCurrent{};

    /// The tip's ADC count: the true temperature on the uncalibrated scale.
    [[nodiscard]] std::uint16_t raw() const {
        return static_cast<std::uint16_t>(std::lround(std::clamp(tip / 0.01115, 0.0, 65535.0)));
    }

    /// What the station reads: the count through the calibration.
    [[nodiscard]] double measured() const {
        return TipReading::count(TipReading::temperature(raw(), calibration)) / 100.0;
    }

    // the Telemetry window
    double       sum{};
    double       min{};
    double       max{};
    std::uint8_t samples{};
    std::uint8_t heated{};

    [[nodiscard]] bool latched() const { return state == Protocol::State::shutdown; }

    [[nodiscard]] bool guardLatched() const { return tipFault != 0; }

    [[nodiscard]] bool forcing() const { return forced != 0; }

    /// The pins as the station drives them now (Status.outputs): tip 1 selected, the common switch while the loop
    /// heats, the forced ones as forced; after the guard's latch the safe state - every switch open.
    [[nodiscard]] std::uint16_t outputs() const {
        if(guardLatched()) { return 0; }
        auto const own = static_cast<std::uint16_t>(
          Protocol::idleOutputs
          | (heaterOn && !forcing() ? std::uint16_t{Protocol::tipComSw} : std::uint16_t{0}));
        return static_cast<std::uint16_t>((own & ~forced) | forcedValues);
    }

    [[nodiscard]] static double milli(Protocol::MilliAmps16 i) {
        return static_cast<double>(i.numerical_value_in(Protocol::si::milli<Protocol::si::ampere>))
             / 1000.0;
    }

    [[nodiscard]] static Protocol::MilliAmps16 milliAmps(double amps) {
        return Protocol::MilliAmps16{
          static_cast<std::int16_t>(std::lround(std::clamp(amps * 1000.0, -32'768.0, 32'767.0))),
          Protocol::si::milli<Protocol::si::ampere>};
    }

    /// Whether `fet`, shorted, lets its switch conduct in this half-cycle (`positive`: its mains polarity): a FET
    /// shorted conducts in one polarity only, through its partner's body diode - Q10 and Q14 in the positive
    /// half-cycles (a negative current), Q9 and Q13 in the negative ones; both FETs of a switch in both.
    [[nodiscard]] static bool shorts(Fet  fet,
                                     bool positive,
                                     bool common) {
        switch(fet) {
        case Fet::none:   return false;
        case Fet::q9:     return common && !positive;
        case Fet::q10:    return common && positive;
        case Fet::q13:    return !common && !positive;
        case Fet::q14:    return !common && positive;
        case Fet::common: return common;
        case Fet::tip1:   return !common;
        }
        return false;
    }

    /// Whether current flows through tip 1's loop: COMMON_SW and TIP1_SW in series, each closed or with a FET in
    /// `fets` that conducts in this polarity.
    [[nodiscard]] static bool loopConducts(std::vector<Fet> const& fets,
                                           bool                    positive,
                                           std::uint16_t           pins) {
        auto const any = [&](bool common) {
            return std::ranges::any_of(fets, [&](Fet f) { return shorts(f, positive, common); });
        };
        bool const common = (pins & Protocol::tipComSw) != 0 || any(true);
        bool const tip1   = (pins & Protocol::tip1Sw) != 0 || any(false);
        return common && tip1;
    }

    /// The current sample of this half-cycle, and what the tip guard makes of it (Er9).
    void measureCurrent(bool positive) {
        auto const pins   = outputs();
        bool const closed = (pins & Protocol::tipComSw) != 0 && (pins & Protocol::tip1Sw) != 0;
        auto const sign   = positive ? -1.0 : 1.0;
        bool const faulty = halfCycles >= faultFrom;
        auto const p      = positive ? 0U : 1U;
        double     amps   = sign * noiseAmps;
        if(closed || (faulty && loopConducts(stuckFets, positive, pins))) {
            amps = sign * heatAmps;
        } else if(faulty && loopConducts({leakFet}, positive, pins) && (leakCount[p]++ % 2) == 0) {
            amps = sign * leakAmps;
        }
        current    = amps;
        rawCurrent = static_cast<std::uint16_t>(
          std::lround(std::clamp(rawZero + amps * rawPerAmp, 0.0, 65520.0)));
        if(heaterOn) {   // a heated half-cycle: its current is the heat's, the runs start again
            runAll = 0;
            run    = {};
            return;
        }
        auto& w = offWindow[p];
        w.sum += amps;
        if(std::abs(amps) > std::abs(w.extreme)) { w.extreme = amps; }
        ++w.n;
        if(guardLatched() || halfCycles < 8) {
            return;
        }   // the first 8: the current zero (nothing heats)
        if(std::abs(amps) <= 0.5) {
            runAll = 0;
            run[p] = 0;
            return;
        }
        ++runAll;
        ++run[p];
        if(runAll >= 3 || run[p] >= 3) {
            stuck = Protocol::StuckSwitch{
              .current     = milliAmps(amps),
              .positive    = positive,
              .runPositive = static_cast<std::uint8_t>(std::min(run[0], 255U)),
              .runNegative = static_cast<std::uint8_t>(std::min(run[1], 255U)),
              .outputs     = pins,
              .forced      = forced};
            tipFault     = 9;   // TipFault::stuckOn: latched, the safe state, Shutdown
            state        = Protocol::State::shutdown;
            forced       = 0;
            forcedValues = 0;
        }
    }

    /// The last second's off current, for a Diagnostics; the window starts again.
    void takeOffCurrent() {
        for(std::size_t i = 0; i < offWindow.size(); ++i) {
            auto const& w = offWindow[i];
            offCurrent[i] = w.n == 0 ? Protocol::OffCurrent{}
                                     : Protocol::OffCurrent{.mean       = milliAmps(w.sum / w.n),
                                                            .extreme    = milliAmps(w.extreme),
                                                            .halfCycles = static_cast<std::uint8_t>(
                                                              std::min(w.n, 255U))};
        }
        offWindow = {};
    }

    /// A gain or time in its SI unit (1/°C, s/°C, s) as a double, for the model below.
    template<typename Q>
    [[nodiscard]] static double si(Q    q,
                                   auto unit) {
        return q.template force_in<double>(unit).numerical_value_in(unit);
    }

    [[nodiscard]] static double degrees(Protocol::DegC c) {
        return static_cast<double>(c.numerical_value_in(Protocol::si::degree_Celsius));
    }

    /// Half-cycles (100 a second) in `d`.
    [[nodiscard]] static std::uint32_t halfCyclesIn(Protocol::Seconds16 d) {
        return d.count() * 100U;
    }

    void step() {
        ++halfCycles;
        ++conversions;
        if(halfCycles >= latchAt) { state = Protocol::State::shutdown; }
        if(forced != 0 && (halfCycles >= forcedUntil || latched())) {
            holdOver     = !latched();
            forced       = 0;
            forcedValues = 0;
        }
        switch(state) {
        case Protocol::State::sleep:
            // before the delay the setpoint stays what it was (Application's Sleep)
            if(halfCycles - enteredSleepAt >= halfCyclesIn(values.sleepDelay)) {
                setpoint = degrees(values.sleep);
            }
            if(!inHolder) {
                state          = Protocol::State::solder;
                lastHandlingAt = halfCycles;
            } else if(halfCycles - lastHandlingAt > halfCyclesIn(values.standby)) {
                state = Protocol::State::standby;
            }
            break;
        case Protocol::State::solder:
            setpoint = degrees(values.solder);
            if(inHolder) {
                state          = Protocol::State::sleep;
                enteredSleepAt = halfCycles;
                lastHandlingAt = halfCycles;
            } else if(halfCycles - lastHandlingAt > halfCyclesIn(values.standby)) {
                state = Protocol::State::standby;
            }
            break;
        case Protocol::State::standby:
            setpoint = 0;   // left by a handling event (toggleHolder)
            break;
        default: setpoint = 0; break;
        }

        // Temp::adcCallback: the PD output every ten half-cycles, its heat spread over them (the delivery: a
        // half-cycle heats once the account reached one) - no heat while forced or latched
        if(burstLeft == 0) {
            auto const       error = setpoint - measured();
            auto const       tau   = std::chrono::duration<double>{values.tau}.count();
            constexpr double dt    = 0.1;
            derivative = (-(2 * si(values.kd, Protocol::secondPerDegC) * (measured() - lastTip))
                          + (2 * tau - dt) * derivative)
                       / (2 * tau + dt);
            lastTip    = measured();
            pidOut = std::clamp(si(values.kp, Protocol::perDegC) * error + derivative, 0.0, 10.0);
            burstLeft = 10;
        }
        --burstLeft;
        bool loopHeats = false;
        if(!latched() && !forcing()) {
            delivered += std::max(pidOut - 0.2, 0.0) / 10.0;
            loopHeats = delivered >= 1.0;
            if(loopHeats) { delivered -= 1.0; }
        } else {
            delivered = 0;
        }
        bool const com = (forcedValues & Protocol::tipComSw) != 0;
        bool const tip1
          = (forced & Protocol::tip1Sw) == 0 || (forcedValues & Protocol::tip1Sw) != 0;
        heaterOn = forcing() ? com && (forced & Protocol::tipComSw) != 0 && tip1 : loopHeats;
        bool const positive = halfCycles % 2 == 0;
        measureCurrent(positive);
        if(guardLatched()) { heaterOn = false; }

        // the tip: about 4 °C a half-cycle with the full current into 25 °C surroundings, some 30 s to cool
        tip += 4.0 * std::abs(current) / heatAmps - (tip - 25.0) * 0.003;

        auto const reading = measured();
        if(samples == 0) {
            min = reading;
            max = reading;
        }
        if(samples != 0xFF) {
            min = std::min(min, reading);
            max = std::max(max, reading);
            sum += reading;
            ++samples;
            if(heaterOn) { ++heated; }
        }
    }

    /// The holder signal changed (SIGUSR1): a handling event, as the firmware counts one.
    void toggleHolder() {
        inHolder       = !inHolder;
        lastHandlingAt = halfCycles;
        if(state == Protocol::State::standby) {
            state          = Protocol::State::sleep;
            enteredSleepAt = halfCycles;
        }
    }

    static Protocol::DeciDegC deci(double c) {
        return {static_cast<std::int16_t>(std::lround(c * 10)), Protocol::deciDegC};
    }

    Protocol::Telemetry telemetry() {
        Protocol::Telemetry t{
          .tip        = deci(samples == 0 ? measured() : sum / samples),
          .tipMin     = deci(samples == 0 ? measured() : min),
          .tipMax     = deci(samples == 0 ? measured() : max),
          .setpoint   = deci(setpoint),
          .rawTemp    = raw(),
          .rawCurrent = rawCurrent,
          .pid = Protocol::HalfCycles100{static_cast<std::uint16_t>(std::lround(pidOut * 100)),
                                         Protocol::hundredths},
          .halfCycles   = samples,
          .heatedCycles = heated,
        };
        sum     = 0;
        samples = 0;
        heated  = 0;
        return t;
    }

    [[nodiscard]] Protocol::Diagnostics diagnostics() const {
        return Protocol::Diagnostics{
          .mainsHalfPeriod = {Protocol::Micros16{10'000}, Protocol::Micros16{10'000}},
          .transformer     = deci(30.0 + tip / 200),
          .resetCause      = Protocol::ResetCause::por,
          .fusesOk         = true,
          .eepromPending   = false,
          .eeprom          = values.solder, // the solder temp is stored at once
          .maxTurn         = Protocol::Micros32{850},
          .adcConversions  = conversions * 2,
          .probe           = {},
          .uart            = {},
          .offCurrent      = offCurrent,
          .stuck           = stuck,
        };
    }

    [[nodiscard]] Protocol::Status status() const {
        std::uint8_t flags = 0;
        if(heaterOn) { flags |= Protocol::Flag::heaterOn; }
        if(inHolder) { flags |= Protocol::Flag::tipInSleep; }
        if(latched()) { flags |= Protocol::Flag::latched; }
        if(guardLatched()) { flags |= Protocol::Flag::tipNotHeating; }
        auto const led = latched()                         ? std::array<std::uint8_t, 3>{10, 0, 0}
                       : heaterOn                          ? std::array<std::uint8_t, 3>{1, 0, 0}
                       : state == Protocol::State::sleep   ? std::array<std::uint8_t, 3>{0, 3, 0}
                       : state == Protocol::State::standby ? std::array<std::uint8_t, 3>{1, 1, 0}
                                                           : std::array<std::uint8_t, 3>{0, 0, 0};
        return Protocol::Status{
          .state    = state,
          .adc      = Protocol::AdcState::waitTemp,
          .flags    = flags,
          .ledR     = led[0],
          .ledG     = led[1],
          .ledB     = led[2],
          .preset   = values.solder,
          .uptime   = Protocol::Uptime{halfCycles * 10ULL},
          .latchIn  = Protocol::Seconds32{latched() ? 0U : (latchAt - halfCycles) / 100U},
          .tipFault = tipFault,
          .forced   = forced,
          .outputs  = outputs(),
        };
    }
};

int listenOn(std::string const& path) {
    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    if(path.size() >= sizeof(address.sun_path)) { return -1; }
    std::memcpy(address.sun_path, path.data(), path.size());
    ::unlink(path.c_str());
    int const fd = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if(fd < 0 || ::bind(fd, reinterpret_cast<sockaddr const*>(&address), sizeof(address)) != 0
       || ::listen(fd, 4) != 0)
    {
        return -1;
    }
    return fd;
}

void sendReport(int                     fd,
                Protocol::Report const& r) {
    if(fd < 0) { return; }
    auto const frame = Host::frame(r);
    static_cast<void>(::send(fd, frame.data(), frame.size(), MSG_NOSIGNAL));
}

}   // namespace

int main(int    argc,
         char** argv) {
    if(argc < 2) {
        std::fprintf(
          stderr,
          "usage: jbc_fake <socket> [latch=SECONDS] [fast=FACTOR] [stuck=FET[,FET]] [leak=FET] "
          "[status=HZ]\n");
        return 2;
    }
    std::string const path{argv[1]};
    std::uint32_t     latchSeconds = 3'600;
    int               fast         = 1;
    using Fet                      = Station::Fet;
    std::vector<Fet> stuckFets;
    unsigned         statusHz = 0;
    Fet              leakFet  = Fet::none;
    auto const       fetOf    = [](std::string_view name) -> std::optional<Fet> {
        if(name == "Q9") { return Fet::q9; }
        if(name == "Q10") { return Fet::q10; }
        if(name == "Q13") { return Fet::q13; }
        if(name == "Q14") { return Fet::q14; }
        if(name == "common") { return Fet::common; }
        if(name == "tip1") { return Fet::tip1; }
        return std::nullopt;
    };
    for(int i = 2; i < argc; ++i) {
        std::string_view const arg{argv[i]};
        if(arg.starts_with("latch=")) {
            latchSeconds = static_cast<std::uint32_t>(std::atoi(arg.substr(6).data()));
        } else if(arg.starts_with("fast=")) {
            fast = std::max(1, std::atoi(arg.substr(5).data()));
        } else if(arg.starts_with("stuck=")) {
            for(auto rest = arg.substr(6); !rest.empty();) {
                auto const comma = rest.find(',');
                auto const fet   = fetOf(rest.substr(0, comma));
                if(!fet) {
                    std::fprintf(stderr,
                                 "stuck=Q9|Q10|Q13|Q14|common|tip1[,...], not %s\n",
                                 argv[i]);
                    return 2;
                }
                stuckFets.push_back(*fet);
                rest
                  = comma == std::string_view::npos ? std::string_view{} : rest.substr(comma + 1);
            }
        } else if(arg.starts_with("status=")) {
            statusHz = static_cast<unsigned>(std::atoi(arg.substr(7).data()));
        } else if(arg.starts_with("leak=") && fetOf(arg.substr(5))) {
            leakFet = *fetOf(arg.substr(5));
        } else {
            std::fprintf(stderr, "unknown: %s\n", argv[i]);
            return 2;
        }
    }
    std::signal(SIGUSR1, [](int) { holderToggles = holderToggles + 1; });
    std::signal(SIGUSR2, [](int) { resets = resets + 1; });
    std::signal(SIGTERM, [](int) { quit = 1; });
    std::signal(SIGINT, [](int) { quit = 1; });

    if(path.size() >= sizeof(sockaddr_un::sun_path)) {
        std::fprintf(stderr,
                     "%s: longer than a unix socket path may be (%zu bytes)\n",
                     path.c_str(),
                     sizeof(sockaddr_un::sun_path) - 1);
        return 1;
    }
    int const listener = listenOn(path);
    if(listener < 0) {
        std::fprintf(stderr, "cannot listen on %s: %s\n", path.c_str(), std::strerror(errno));
        return 1;
    }
    std::printf("jbc_fake on %s\n", path.c_str());
    std::fflush(stdout);

    Remote::Values flash = Remote::defaults();   // the EEPROM emulation: survives a reset
    // the calibration record (ApplicationConfig.hpp StoredCalibration): apart from the tunables, survives a reset
    Protocol::TipCalibration flashCal{.value      = TipReading::defaultCalibration,
                                      .calibrated = false,
                                      .pending    = false};
    auto const               boot = [&] {
        Station s;
        s.values      = flash;
        s.calibration = flashCal.value;
        s.latchAt     = latchSeconds * 100U;
        s.stuckFets   = stuckFets;
        s.leakFet     = leakFet;
        return s;
    };
    Station                              station = boot();
    int                                  client  = -1;
    Host::FrameReader<Protocol::Command> reader;
    int                                  seenHolder = 0;
    int                                  seenResets = 0;
    auto                                 nextStep   = Clock::now();
    std::uint32_t                        lastStatus = 0;
    Protocol::Status                     sentStatus{};
    bool                                 sendTunables    = true;
    bool                                 sendCalibration = true;

    while(quit == 0) {
        pollfd fds[2]{
          {listener, POLLIN, 0},
          {  client, POLLIN, 0}
        };
        ::poll(fds, client >= 0 ? 2 : 1, 2);

        if(holderToggles != seenHolder) {
            seenHolder = holderToggles;
            station.toggleHolder();
            std::printf("%s\n", station.inHolder ? "in holder" : "in hand");
            std::fflush(stdout);
        }
        if(resets != seenResets) {
            seenResets = resets;
            station    = boot();
            lastStatus = 0;
            // as the firmware's first Status after a boot: at once, not when a field happens to change (the heater
            // on before and after the reset sent none for a second - uptime past the last one, no reset seen)
            sentStatus      = Protocol::Status{};
            sendTunables    = true;
            sendCalibration = true;
            std::printf("reset\n");
            std::fflush(stdout);
        }
        if((fds[0].revents & POLLIN) != 0) {
            int const fd = ::accept4(listener, nullptr, nullptr, SOCK_CLOEXEC);
            if(client < 0) {
                client = fd;
                reader.clear();
            } else if(fd >= 0) {
                ::close(fd);   // one at a time
            }
        }
        if(client >= 0 && (fds[1].revents & (POLLIN | POLLHUP | POLLERR)) != 0) {
            std::byte  chunk[256];
            auto const n = ::recv(client, chunk, sizeof(chunk), 0);
            if(n <= 0) {
                ::close(client);
                client = -1;
            } else {
                reader.append(std::span<std::byte const>{chunk, static_cast<std::size_t>(n)});
            }
        }

        // remote/Remote.hpp's serve()
        while(auto const command = reader.next()) {
            auto const out = Remote::handle(*command, station.values, station.latched());
            if(out.solderChanged) { flash.solder = station.values.solder; }
            if(out.store) {
                flash        = station.values;
                sendTunables = true;
            }
            if(out.calibrate) {
                station.calibration = out.calibration;
                flashCal        = {.value = out.calibration, .calibrated = true, .pending = false};
                sendCalibration = true;
            }
            if(out.force) {
                // as Temp::force: not once the guard latched (the handler refused already while Shutdown)
                if(!station.guardLatched()) {
                    station.forced       = out.forceMask;
                    station.forcedValues = out.forceValues;
                    station.forcedUntil  = station.halfCycles + out.forceHold.count() / 10U;
                    station.holdOver     = false;
                }
                std::printf("force mask=%#x values=%#x hold=%u seq=%u%s\n",
                            unsigned{out.forceMask},
                            unsigned{out.forceValues},
                            unsigned{out.forceHold.count()},
                            unsigned{out.ack.seq},
                            out.ack.code == Protocol::Ack::Code::ok ? "" : " (refused)");
                std::fflush(stdout);
            }
            sendReport(client, Protocol::Report{out.ack});
            if(out.force) { sendReport(client, Protocol::Report{station.status()}); }
            if(out.sendAll || out.changed) { sendTunables = true; }
            if(out.sendAll) { sendCalibration = true; }
            if(out.sendAll) {   // as the firmware: Status, Diagnostics and Tunables
                sendReport(client, Protocol::Report{station.status()});
                sendReport(client, Protocol::Report{station.diagnostics()});
            }
        }
        if(sendTunables) {
            sendReport(client,
                       Protocol::Report{
                         Protocol::Tunables{station.values, flash}
            });
            sendTunables = false;
        }
        if(sendCalibration) {
            sendReport(client, Protocol::Report{flashCal});
            sendCalibration = false;
        }

        // the simulation catches up with the wall clock, 10 ms a step (fast: shorter)
        auto const stepEvery = std::chrono::microseconds{10'000 / fast};
        auto const now       = Clock::now();
        while(nextStep <= now) {
            nextStep += stepEvery;
            station.step();
            if(station.holdOver) {
                station.holdOver = false;
                std::printf("force released: hold over\n");
                std::fflush(stdout);
            }
            if(station.halfCycles % 10 == 0) {
                sendReport(client, Protocol::Report{station.telemetry()});
            }
            auto const s = station.status();
            // Remote::Station::sameStatus: state, flags, LED, preset, fault, force - every change of the heater
            // flag too, so up to one a half-cycle while the delivery interleaves the heat
            bool const changed = s.state != sentStatus.state || s.flags != sentStatus.flags
                              || s.preset != sentStatus.preset || s.tipFault != sentStatus.tipFault
                              || s.forced != sentStatus.forced;
            bool const flood
              = statusHz != 0 && station.halfCycles - lastStatus >= std::max(1U, 100U / statusHz);
            if(changed || flood || station.halfCycles - lastStatus >= 100) {
                sendReport(client, Protocol::Report{s});
                sentStatus = s;
                lastStatus = station.halfCycles;
            }
            if(station.halfCycles % 100 == 50) {
                station.takeOffCurrent();
                sendReport(client, Protocol::Report{station.diagnostics()});
            }
        }
    }
    if(client >= 0) { ::close(client); }
    ::close(listener);
    ::unlink(path.c_str());
    return 0;
}
