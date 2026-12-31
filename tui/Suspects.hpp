#pragma once
// What a fault can mean, for jbc_tui's Suspects panel: the heater current the station reports (Diagnostics.offCurrent:
// the unheated half-cycles' peak current per mains polarity; Diagnostics.stuck: what Er9 tripped on) and the tip
// guard's fault (Status.tipFault) turned into the parts to look at. No screen, no clock: tests/tui_model_test.cpp.
//
// Sources: the fault causes from src/TipGuard.hpp's header and jbc CLAUDE.md "The safety latch"; the parts and the
// sign rules from plans/jbc_stuck_switch/PLAN.md (the KiCad netlist): every switch is two MOSFETs source to source, and
// one of them shorted conducts in ONE mains polarity only (through the other's body diode). U18 (ACS725) reads
// positive for current from IP+ (TIP_COM) to IP- (toward COMMON_SW):
//   - COMMON_SW (Q9/Q10, driver U23, PA10) with TIP1_SW closed (idle): positive = Q9 shorted, negative = Q10;
//   - TIP1_SW (Q13/Q14, driver U25, PA9) with COMMON_SW closed (forced): positive = Q13, negative = Q14.
#include "TipGuard.hpp"
#include "remote/Protocol.hpp"

#include <array>
#include <cstdint>
#include <cstdlib>
#include <format>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace Tui {

/// The tip guard's cause in a byte from the station; nullopt for one this program does not know.
constexpr std::optional<TipFault> tipFaultOf(std::uint8_t code) {
    if(code > std::to_underlying(TipFault::secondTool)) { return std::nullopt; }
    return static_cast<TipFault>(code);
}

/// The tip guard's cause (Protocol::Status::tipFault), as the station's "Er<n>" and in words, with how it clears.
constexpr std::string_view tipFaultText(std::uint8_t code) {
    constexpr std::string_view unknown = "tip guard: unknown cause";
    auto const                 fault   = tipFaultOf(code);
    if(!fault) { return unknown; }
    switch(*fault) {
    case TipFault::none: return "tip guard ok";
    case TipFault::noRise:
        return "Er1 tip not heating from cold: sensor or front end fault (power cycle)";
    case TipFault::slowRise:
        return "Er2 no rise for the heat delivered: sensor or front end fault (power cycle)";
    case TipFault::stuck:
        return "Er3 tip reading stuck while heating: ADC or front end fault (power cycle)";
    case TipFault::overRange:
        return "Er4 tip reading over range: held, clears 3 s after it is plausible";
    case TipFault::fullPowerTooLong:
        return "Er5 setpoint not reached for the heat delivered: front end fault (power cycle)";
    case TipFault::tooLittleRise:
        return "Er6 too little rise for the heater current: front end gain (power cycle)";
    case TipFault::noCurrent:
        return "Er7 no heater current: tip out or heater open; held, clears when it draws";
    case TipFault::currentSense:
        return "Er8 current sensor zero implausible: current sense fault (power cycle)";
    case TipFault::stuckOn:
        return "Er9 current while switched off: a switch does not open (power cycle)";
    case TipFault::jumping:
        return "Er10 tip reading jumps: no thermocouple on the input; held, clears 3 s after "
               "steady";
    case TipFault::secondTool:
        return "Er11 a tool in another connector: held, clears 3 s after it is unplugged";
    }
    return unknown;
}

/// What the tip guard calls no current (safetyConfig::noCurrent, 0.5 A): an unheated half-cycle above it is a switch
/// that does not open (Er9 counts it).
inline constexpr Protocol::MilliAmps16 offCurrentLimit = mp_units::value_cast<std::int16_t>(
  safetyConfig::noCurrent.in(Protocol::si::milli<Protocol::si::ampere>));

inline int milliAmps(Protocol::MilliAmps16 i) {
    return int{i.numerical_value_in(Protocol::si::milli<Protocol::si::ampere>)};
}

/// A current with its sign: "+12 mA" below an ampere, "-11.70 A" from one on.
inline std::string signedCurrent(Protocol::MilliAmps16 i) {
    auto const mA = milliAmps(i);
    if(std::abs(mA) < 1000) { return std::format("{:+} mA", mA); }
    return std::format("{:+.2f} A", mA / 1000.0);
}

/// One polarity's off current at or above offCurrentLimit (its mean or its extreme).
inline bool offCurrentHigh(Protocol::OffCurrent const& o) {
    auto const limit = milliAmps(offCurrentLimit);
    return o.halfCycles != 0
        && (std::abs(milliAmps(o.mean)) >= limit || std::abs(milliAmps(o.extreme)) >= limit);
}

/// "-11.70 A mean, extreme -12.22 A (50)", "none" without a half-cycle.
inline std::string offCurrentText(Protocol::OffCurrent const& o) {
    if(o.halfCycles == 0) { return "no unheated half-cycle"; }
    return signedCurrent(o.mean) + " mean, extreme " + signedCurrent(o.extreme) + " ("
         + std::to_string(o.halfCycles) + ")";
}

/// The heater current a raw current conversion means (Telemetry.rawCurrent), from the sensor's NOMINAL zero (VCC x 0.5
/// = 1.65 V; the station's own measured zero is not reported) - a rough figure, the off current above is the
/// station's own.
inline Protocol::MilliAmps16 nominalCurrent(std::uint16_t raw) {
    constexpr double zero = 1.65 * 65520.0 / 2.5;
    constexpr double perAmp
      = safetyConfig::currentRawPerAmp.numerical_value_in(mp_units::one / mp_units::si::ampere);
    auto const mA = (static_cast<double>(raw) - zero) / perAmp * 1000.0;
    return Protocol::MilliAmps16{static_cast<std::int16_t>(std::clamp(mA, -32'768.0, 32'767.0)),
                                 Protocol::si::milli<Protocol::si::ampere>};
}

/// A heater switch of a tip's loop, as the board has it.
struct HeaterSwitch {
    std::string_view name;
    std::string_view fets;
    std::string_view driver;
    std::string_view pin;
    std::string_view positiveFet;   ///< shorted, it conducts a positive current
    std::string_view negativeFet;
};

inline constexpr HeaterSwitch commonSwitch{"COMMON_SW", "Q9/Q10", "U23", "PA10", "Q9", "Q10"};
/// The selected channel's (remote/Outputs.hpp): each has its FET at the tip's TC wire second.
inline constexpr std::array<HeaterSwitch, Protocol::channels> tipSwitchParts{
  {{"TIP1_SW", "Q13/Q14", "U25", "PA9", "Q13", "Q14"},
   {"TIP2_SW", "Q3/Q4", "U20", "PA8", "Q3", "Q4"},
   {"TIP3_SW1", "Q5/Q6", "U21", "PA6", "Q5", "Q6"}}
};

/// Channel 1's for a number no channel has.
constexpr HeaterSwitch const& tipSwitchPart(std::uint8_t channel) {
    auto const c
      = Protocol::connector(channel);   // tweezers: arm A's, the one closed while nothing heats
    return tipSwitchParts[c >= 1 && c <= Protocol::channels ? c - 1U : 0U];
}

/// Which switch of the tip's loop was the open one, by the pins: a tip switch high and tipComSw low = COMMON_SW (idle),
/// tipComSw high and every tip switch low = the tip's (forced); all low = both should block.
enum class OpenSwitch : std::uint8_t { common, tip, both, none };

constexpr OpenSwitch openSwitch(std::uint16_t pins) {
    bool const com = (pins & Protocol::tipComSw) != 0;
    bool const tip = (pins & Protocol::tipSwitches) != 0;
    return tip && !com  ? OpenSwitch::common
         : com && !tip  ? OpenSwitch::tip
         : !com && !tip ? OpenSwitch::both
                        : OpenSwitch::none;
}

/// The FET a one-polarity current names: the switch's positive or negative one.
inline std::string_view fetFor(HeaterSwitch const& s,
                               int                 mA) {
    return mA > 0 ? s.positiveFet : s.negativeFet;
}

inline constexpr std::string_view confirmFet
  = "(confirm: power off, J8 pulled, diode test drain to SWITCH_S ~0 both ways)";

/// What the tip guard's fault can mean: the parts to look at.
inline std::string_view faultCauses(std::uint8_t code) {
    constexpr std::string_view unknown = "an unknown fault code";
    auto const                 fault   = tipFaultOf(code);
    if(!fault) { return unknown; }
    switch(*fault) {
    case TipFault::none: return "";
    case TipFault::noRise:
        return "no rise from cold at full power: a dead or shorted thermocouple, the front end "
               "(U16 LT1789, the U15 "
               "ADG734 thermocouple select), a reading at the zero rail - or no heat reached the "
               "tip";
    case TipFault::slowRise:
        return "the heat was not answered: a sensor stuck or reading hot, a reading that falls, "
               "the front end (U16, "
               "U15) - while the heater current fell (the heater heats up in open air)";
    case TipFault::stuck:
        return "the raw tip conversion stuck while heating: a frozen ADC or the front end at a "
               "rail (U16, its supply, "
               "VREFB U19 LM4040)";
    case TipFault::overRange:
        return "the reading over 600 °C: an open thermocouple input, or the tip really that hot (a "
               "switch that does "
               "not open: see the off current)";
    case TipFault::fullPowerTooLong:
        return "the setpoint not reached for the heat delivered: too little front-end gain (U16, "
               "R40), a reading "
               "low, the calibration - or a joint taking more heat than the heater gives";
    case TipFault::tooLittleRise:
        return "too little rise for the heater current: the front end's gain (U16 LT1789, RG = "
               "R40), the calibration; tweezers: an arm whose sensor hardly answers a burst of "
               "heat - its "
               "thermocouple or a contact in the plug or the stand";
    case TipFault::noCurrent:
        return "no current: no cartridge in the selected channel, open heater, a switch that does "
               "not "
               "close (COMMON_SW U23, "
               "the tip's), fuse F3 / F4";
    case TipFault::currentSense:
        return "current sensor zero out of range: U18 ACS725 / its supply, or a one-polarity stuck "
               "switch already "
               "there at boot (it moves the zero by half its current)";
    case TipFault::stuckOn:
        return "current while switched off: a switch that does not open - COMMON_SW (Q9/Q10, U23) "
               "with the tip "
               "selected, or the tip's own (channel 1: TIP1_SW Q13/Q14, U25) while COMMON_SW is "
               "forced; or their drive (U3 "
               "TLC59211, PA10 / "
               "PA9)";
    case TipFault::jumping:
        return "the reading jumps: no thermocouple on the input - the cartridge out of the handle "
               "(TC+ on the "
               "floating heater winding) without the remove signal";
    case TipFault::secondTool:
        return "two tools plugged in: the connectors share shell and COM, both would heat - unplug "
               "the other one";
    }
    return unknown;
}

/// Er9's verdict from what it tripped on: the switch that was open and the FET or the drive.
inline std::vector<std::string> stuckVerdict(Protocol::StuckSwitch const& s,
                                             HeaterSwitch const&          tipSwitch) {
    std::vector<std::string> out;
    auto const               mA = milliAmps(s.current);
    out.push_back(
      std::format("tripped on {} in a {} half-cycle; unheated with current in a row: + {} / - {}",
                  signedCurrent(s.current),
                  s.positive ? "positive" : "negative",
                  unsigned{s.runPositive},
                  unsigned{s.runNegative}));
    bool const onePolarity = s.runPositive == 0 || s.runNegative == 0;
    auto const named       = [&](HeaterSwitch const& sw) {
        if(onePolarity && mA != 0) {
            return std::format("{} ({}, driver {}): {} shorted {}",
                               sw.name,
                               sw.fets,
                               sw.driver,
                               fetFor(sw, mA),
                               confirmFet);
        }
        return std::format(
          "both FETs of {} ({}), or its driver ({} VOM1271, U3 TLC59211, the MCU pin {})",
          sw.name,
          sw.fets,
          sw.driver,
          sw.pin);
    };
    switch(openSwitch(s.outputs)) {
    case OpenSwitch::common: out.push_back(named(commonSwitch)); break;
    case OpenSwitch::tip:    out.push_back(named(tipSwitch)); break;
    case OpenSwitch::both:
        out.push_back(std::format("COMMON_SW and {} both conduct", tipSwitch.name));
        break;
    case OpenSwitch::none: out.emplace_back(faultCauses(std::uint8_t{9})); break;
    }
    return out;
}

/// The banner when Er9's safe state did not stop the current (the backup switch fails too).
inline std::string backupFailBanner(Protocol::MilliAmps16 mean,
                                    HeaterSwitch const&   tipSwitch) {
    return std::format(
      "Er9 and current still flows after the safe state ({} mean): {} conducts too (negative "
      "current: {} shorted; positive: {}), or its driver {} / U3. The station cannot switch "
      "the heater off: pull the tip, switch the station off.",
      signedCurrent(mean),
      tipSwitch.name,
      tipSwitch.negativeFet,
      tipSwitch.positiveFet,
      tipSwitch.driver);
}

/// The Suspects panel: a headline per finding, then what it can mean. Empty: nothing to suspect.
struct Suspects {
    std::string banner;   ///< the station cannot switch the heater off: shown in red, above all
    std::vector<std::string> lines;
};

/// From the station's last Status and Diagnostics; `backupFail`: the off current Er9's safe state did not stop
/// (Model::backupFail); `channel`: the connector the station heats (its tunable).
inline Suspects suspects(std::optional<Protocol::Status> const&      status,
                         std::optional<Protocol::Diagnostics> const& diagnostics,
                         std::optional<Protocol::MilliAmps16>        backupFail,
                         std::uint8_t                                channel = 1) {
    Suspects    out;
    auto const& tipPart = tipSwitchPart(channel);
    if(backupFail) { out.banner = backupFailBanner(*backupFail, tipPart); }
    std::uint8_t const fault = status ? status->tipFault : std::uint8_t{0};
    bool               named = false;   // Er9 named the switch from what it tripped on
    if(fault != 0) {
        out.lines.emplace_back(tipFaultText(fault));
        if(tipFaultOf(fault) == TipFault::stuckOn && diagnostics && diagnostics->stuck) {
            for(auto& l : stuckVerdict(*diagnostics->stuck, tipPart)) {
                out.lines.push_back(std::move(l));
            }
            named = true;
        } else {
            out.lines.emplace_back(faultCauses(fault));
        }
    }
    if(!diagnostics || named) { return out; }
    // the off current now: a switch that does not open shows here before (and without) Er9
    auto const& off = diagnostics->offCurrent;
    bool const  pos = offCurrentHigh(off[0]);
    bool const  neg = offCurrentHigh(off[1]);
    if(!pos && !neg) { return out; }
    auto const pins = status ? openSwitch(status->outputs) : OpenSwitch::none;
    auto const sw   = pins == OpenSwitch::common ? &commonSwitch
                    : pins == OpenSwitch::tip    ? &tipPart
                                                 : nullptr;
    if(pos != neg) {
        auto const& o  = pos ? off[0] : off[1];
        auto const  mA = milliAmps(o.extreme) != 0 ? milliAmps(o.extreme) : milliAmps(o.mean);
        out.lines.push_back(std::format(
          "off current {} in the {} half-cycles only: a switch is starting to leak, one "
          "FET",
          signedCurrent(o.mean),
          pos ? "positive" : "negative"));
        if(sw != nullptr) {
            out.lines.push_back(std::format("{} ({}, driver {}): {} {}",
                                            sw->name,
                                            sw->fets,
                                            sw->driver,
                                            fetFor(*sw, mA),
                                            confirmFet));
        } else if(pins == OpenSwitch::both) {
            out.lines.push_back(
              std::format("both switches open and still current: COMMON_SW and {} both conduct",
                          tipPart.name));
        } else {
            out.lines.push_back(
              std::format("{} current: Q9 / {} shorted for a positive one, Q10 / {} for a negative "
                          "one (the open switch's pair)",
                          mA > 0 ? "a positive" : "a negative",
                          tipPart.positiveFet,
                          tipPart.negativeFet));
        }
        return out;
    }
    out.lines.push_back(
      std::format("off current in both polarities ({} / {}): a switch does not open",
                  signedCurrent(off[0].mean),
                  signedCurrent(off[1].mean)));
    if(sw != nullptr) {
        out.lines.push_back(std::format(
          "both FETs of {} ({}), or its driver ({} VOM1271, U3 TLC59211, the MCU pin {})",
          sw->name,
          sw->fets,
          sw->driver,
          sw->pin));
    } else if(pins == OpenSwitch::both) {
        out.lines.push_back(
          std::format("both switches open and still current: COMMON_SW and {} both conduct",
                      tipPart.name));
    }
    return out;
}

}   // namespace Tui
