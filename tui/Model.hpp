#pragma once
// What jbc_tui knows about the station, and the text it turns that into - no screen, no socket and
// no clock of its own (every call that needs the time is handed `now`), so the host tests
// (tests/tui_model_test.cpp) drive it: the reports as they come, the state of the link, the history
// the graphs draw, the tunables editor, and the lines `--dump` prints.
//
// The station is the truth: everything shown is what it reported last. A command shows only as
// "sent" until its Ack names it.
#include "FrontView.hpp"
#include "Suspects.hpp"
#include "TipGuard.hpp"
#include "Tools.hpp"
#include "remote/Protocol.hpp"
#include "remote/Tunables.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <format>
#include <numbers>
#include <optional>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

namespace Tui {

using Clock     = std::chrono::steady_clock;
using TimePoint = Clock::time_point;

/// The station sends a Status at least every second; this long without any report and it is gone.
inline constexpr auto silence = std::chrono::seconds{3};

/// The graphs' memory: two minutes of Telemetry at 10 Hz.
inline constexpr std::size_t historyLength = 1'200;

/// How far the link got. `missing`: the socket (or device) is not there - no printer runs for this
/// tree. `refused`: it is there, nobody accepts. `waiting`: open, no report yet. `silent`: open, but
/// nothing for Silence (halted, resetting, another firmware). `live`: reports arrive.
enum class LinkState { missing, refused, waiting, silent, live };

constexpr std::string_view name(LinkState s) {
    switch(s) {
    case LinkState::missing: return "missing";
    case LinkState::refused: return "refused";
    case LinkState::waiting: return "waiting";
    case LinkState::silent:  return "silent";
    case LinkState::live:    return "live";
    }
    return "?";
}

constexpr std::string_view name(Protocol::State s) {
    switch(s) {
    case Protocol::State::init:     return "INIT";
    case Protocol::State::sleep:    return "SLEEP";
    case Protocol::State::solder:   return "SOLDER";
    case Protocol::State::remove:   return "REMOVED";
    case Protocol::State::standby:  return "STANDBY";
    case Protocol::State::shutdown: return "SHUTDOWN";
    }
    return "?";
}

constexpr std::string_view name(Protocol::AdcState s) {
    switch(s) {
    case Protocol::AdcState::init:              return "init";
    case Protocol::AdcState::waitTemp:          return "wait temp";
    case Protocol::AdcState::waitCurrentStart:  return "wait peak";
    case Protocol::AdcState::waitCurrent:       return "measure current";
    case Protocol::AdcState::waitHeaterTurnOff: return "wait crossing";
    }
    return "?";
}

constexpr std::string_view name(Protocol::ResetCause c) {
    switch(c) {
    case Protocol::ResetCause::unknown: return "unknown";
    case Protocol::ResetCause::por:     return "power-on";
    case Protocol::ResetCause::bod12:   return "brown-out 1.2 V";
    case Protocol::ResetCause::bod33:   return "brown-out 3.3 V";
    case Protocol::ResetCause::ext:     return "reset pin";
    case Protocol::ResetCause::wdt:     return "watchdog";
    case Protocol::ResetCause::syst:    return "software";
    }
    return "?";
}

constexpr std::string_view name(Protocol::Ack::Code c) {
    switch(c) {
    case Protocol::Ack::Code::ok:           return "ok";
    case Protocol::Ack::Code::clamped:      return "clamped to range";
    case Protocol::Ack::Code::refused:      return "refused (latched)";
    case Protocol::Ack::Code::badIndex:     return "unknown tunable";
    case Protocol::Ack::Code::storePending: return "flash busy, retried by the station";
    case Protocol::Ack::Code::outOfRange:   return "out of range, nothing changed";
    }
    return "?";
}

/// `value` in units of 10^-decimals as a decimal: formatFixed(300, 3) is "0.300", (-5, 1) "-0.5".
inline std::string formatFixed(std::int64_t value,
                               int          decimals) {
    std::int64_t scale = 1;
    for(int i = 0; i < decimals; ++i) { scale *= 10; }
    bool const   negative  = value < 0;
    std::int64_t magnitude = negative ? -value : value;
    std::string  text      = (negative ? "-" : "") + std::to_string(magnitude / scale);
    if(decimals > 0) {
        auto fraction = std::to_string(magnitude % scale);
        text += "." + std::string(static_cast<std::size_t>(decimals) - fraction.size(), '0')
              + fraction;
    }
    return text;
}

/// "0.25" with 3 decimals -> 250: a decimal with at most `decimals` places, an optional leading
/// minus, exactly - no exponent, no unit, nothing past ±2^31.
inline std::optional<std::int32_t> parseFixed(std::string_view text,
                                              int              decimals) {
    while(!text.empty() && text.front() == ' ') { text.remove_prefix(1); }
    while(!text.empty() && text.back() == ' ') { text.remove_suffix(1); }
    bool const negative = !text.empty() && text.front() == '-';
    if(negative) { text.remove_prefix(1); }
    auto const dot   = text.find('.');
    auto const whole = text.substr(0, dot);
    auto const frac  = dot == std::string_view::npos ? std::string_view{} : text.substr(dot + 1);
    if((whole.empty() && frac.empty()) || frac.size() > static_cast<std::size_t>(decimals)
       || whole.size() > 9)
    {
        return std::nullopt;
    }
    std::int64_t value = 0;
    for(auto const c : whole) {
        if(c < '0' || c > '9') { return std::nullopt; }
        value = value * 10 + (c - '0');
    }
    for(int i = 0; i < decimals; ++i) {
        char const c
          = static_cast<std::size_t>(i) < frac.size() ? frac[static_cast<std::size_t>(i)] : '0';
        if(c < '0' || c > '9') { return std::nullopt; }
        value = value * 10 + (c - '0');
    }
    if(negative) { value = -value; }
    if(value > INT32_MAX || value < INT32_MIN) { return std::nullopt; }
    return static_cast<std::int32_t>(value);
}

/// A tunable's value with its unit: "0.300 1/°C", "320 °C".
inline std::string formatTunable(std::size_t  index,
                                 std::int32_t value) {
    auto const info = Remote::view(index);
    return formatFixed(value, info.decimals) + " " + std::string{info.unit};
}

/// The PID's output as "4.25" (half-cycles).
inline std::string formatPid(Protocol::HalfCycles100 q) {
    return formatFixed(static_cast<std::int32_t>(q.numerical_value_in(Protocol::hundredths)), 2);
}

/// Tenths of a degree as "312.4".
/// A temperature as its number in 0.1 °C, and as text with one decimal (the screen's edge: everything before is typed).
inline std::int32_t deci(Protocol::DeciDegC q) { return q.numerical_value_in(Protocol::deciDegC); }

inline std::string deciC(Protocol::DeciDegC q) { return formatFixed(deci(q), 1); }

/// In °C as a double, for the plot.
inline double degrees(Protocol::DeciDegC q) {
    return q.in<double>(Protocol::si::degree_Celsius)
      .numerical_value_in(Protocol::si::degree_Celsius);
}

/// Whole degrees as a number (--dump's lines, which scripts match).
inline unsigned wholeDegrees(Protocol::DegC q) {
    return q.numerical_value_in(Protocol::si::degree_Celsius);
}

// -- the screen's quantities, formatted by mp-units and <chrono> with their own unit symbols ------------------------
// (--dump keeps plain numbers: its lines are matched by scripts.)

/// A temperature in °C with one decimal: "312.4 ℃".
inline std::string shown(Protocol::DeciDegC q) {
    return std::format("{::N[.1f]}", q.in<double>(Protocol::si::degree_Celsius));
}

/// Whole degrees: "320 ℃".
inline std::string shown(Protocol::DegC q) { return std::format("{}", q); }

/// A calibration's gain, °C a count, to the 2^-15 step it is stored in: "0.0111499 ℃".
inline std::string shown(TipReading::PerCount k) {
    return std::format("{::N[.7f]}", k.in<double>(Protocol::si::degree_Celsius));
}

/// A calibration's offset: "-1.25 ℃".
inline std::string shown(TipReading::Offset o) {
    return std::format("{::N[.2f]}", o.in<double>(Protocol::si::degree_Celsius));
}

/// A duration: "850us", "10000us".
template<typename Rep,
         typename Period>
std::string shown(std::chrono::duration<Rep,
                                        Period> d) {
    return std::format("{}", d);
}

/// A temperature difference of whole degrees, to compare telemetry with.
inline Protocol::DeciDegC degreesDiff(std::int16_t c) {
    return Protocol::DeciDegC{static_cast<std::int16_t>(c * 10), Protocol::deciDegC};
}

/// Protocol::Output's names, bit by bit (as remote/Outputs.hpp spells them).
inline constexpr std::array<std::string_view, 11> outputNames{"tipComSw",
                                                              "tip1Sw",
                                                              "tip2Sw",
                                                              "tip3Sw1",
                                                              "tip3Sw2",
                                                              "select48V",
                                                              "sleepSw",
                                                              "tip1TcSw",
                                                              "tip2TcSw",
                                                              "tip3TcSw1",
                                                              "tip3TcSw2"};
static_assert(1U << outputNames.size() == Protocol::allOutputs + 1U,
              "a name for every output");

/// Where each output goes (remote/Outputs.hpp, ~/repos/jbc_solder_station_hw), bit by bit: its pin and its part.
inline constexpr std::array<std::string_view, 11>
  outputPins{"PA10", "PA9", "PA8", "PA6", "PA7", "PA11", "PA5", "PB5", "PB4", "PB3", "PA3"};
inline constexpr std::array<std::string_view, 11> outputParts{"COMMON_SW Q9/Q10, U23",
                                                              "TIP1_SW Q13/Q14, U25",
                                                              "TIP2_SW Q3/Q4",
                                                              "TIP3_SW1 Q5/Q6",
                                                              "TIP3_SW2 Q7/Q8",
                                                              "48V_SW, 24 V off (U2)",
                                                              "TIP_SHELL to +5VL (Q2)",
                                                              "U15 ADG734: TIP1_TC",
                                                              "U15 ADG734: tip 2",
                                                              "U15 ADG734: tip 3, 1",
                                                              "U15 ADG734: tip 3, 2"};
static_assert(outputPins.size() == outputNames.size() && outputParts.size() == outputNames.size());

/// The outputs in `bits` by name, comma separated ("-": none).
inline std::string outputList(std::uint16_t bits) {
    std::string text;
    for(std::size_t i = 0; i < outputNames.size(); ++i) {
        if((bits & (1U << i)) == 0) { continue; }
        if(!text.empty()) { text += ','; }
        text += outputNames[i];
    }
    return text.empty() ? std::string{"-"} : text;
}

// `NAME:0|1[,NAME:0|1 ...][@MS]` (MS default 2000) as a ForceOutputs; `release` is mask 0. nullopt: not that form
// (a plain comment: the at sign would be a doc command).
inline std::optional<Protocol::ForceOutputs> parseForce(std::string_view text,
                                                        std::uint16_t    seq) {
    Protocol::ForceOutputs f{.seq = seq, .mask = 0, .values = 0, .hold = Protocol::Millis16{2000}};
    if(text == "release") { return f; }
    if(auto const at = text.find('@'); at != std::string_view::npos) {
        auto const ms = parseFixed(text.substr(at + 1), 0);
        if(!ms || *ms < 0 || *ms > 0xFFFF) { return std::nullopt; }
        f.hold = Protocol::Millis16{static_cast<std::uint16_t>(*ms)};
        text   = text.substr(0, at);
    }
    while(!text.empty()) {
        auto const comma = text.find(',');
        auto const item  = text.substr(0, comma);
        text = comma == std::string_view::npos ? std::string_view{} : text.substr(comma + 1);
        auto const colon = item.find(':');
        if(colon == std::string_view::npos) { return std::nullopt; }
        auto const level = item.substr(colon + 1);
        if(level != "0" && level != "1") { return std::nullopt; }
        auto const found = std::ranges::find(outputNames, item.substr(0, colon));
        if(found == outputNames.end()) { return std::nullopt; }
        auto const bit
          = static_cast<std::uint16_t>(1U << static_cast<unsigned>(found - outputNames.begin()));
        f.mask = static_cast<std::uint16_t>(f.mask | bit);
        if(level == "1") { f.values = static_cast<std::uint16_t>(f.values | bit); }
    }
    return f.mask == 0 ? std::nullopt : std::optional{f};
}

/// A calibration's gain as °C a count ("0.0111499"), its offset as °C ("-15.00").
inline std::string formatPerCount(TipReading::PerCount k) {
    // 0.01 °C x 2^-15 a count: 10^7 x k / (100 x 2^15) in units of 10^-7 °C
    auto const q15 = std::int64_t{k.numerical_value_in(TipReading::centiDegCQ15)};
    return formatFixed((q15 * 100'000 + 16'384) / 32'768, 7);
}

inline std::string formatOffset(TipReading::Offset o) {
    return formatFixed(o.numerical_value_in(TipReading::centiDegC), 2);
}

// `cal=` of --dump as a SetCalibration (seq `seq`); nullopt with `why` set when it is not one (a plain comment: the
// at sign would be a doc command):
// - `default`: TipReading::defaultCalibration, the uncalibrated reading;
// - `raw:Q15,OFFSET`: the gain in 2^-15 of 0.01 °C a count and the offset in 0.01 °C, exactly as typed - the station
//   judges the range (Ack out of range);
// - `COUNT@DEGC,COUNT@DEGC`: two points of the run sheet's calibration (a tip result, the reference's temperature
//   then, in °C with up to two decimals): the line through both, in the station's own rounding, so the first point
//   reads exactly its temperature; refused here when outside TipReading::valid().
inline std::optional<Protocol::SetCalibration> parseCalibration(std::string_view text,
                                                                std::uint16_t    seq,
                                                                std::string&     why) {
    auto const make = [&](TipReading::Calibration c) {
        return std::optional{
          Protocol::SetCalibration{.seq = seq, .calibration = c}
        };
    };
    if(text == "default") { return make(TipReading::defaultCalibration); }
    auto const comma = text.find(',');
    if(comma == std::string_view::npos) {
        why = "default, raw:Q15,OFFSET or COUNT@DEGC,COUNT@DEGC";
        return std::nullopt;
    }
    auto const first  = text.substr(0, comma);
    auto const second = text.substr(comma + 1);
    if(first.starts_with("raw:")) {
        auto const q15    = parseFixed(first.substr(4), 0);
        auto const offset = parseFixed(second, 0);
        if(!q15 || !offset || *q15 < 0 || *q15 > 0xFFFF || *offset < INT16_MIN
           || *offset > INT16_MAX)
        {
            why = "raw:Q15,OFFSET - Q15 0..65535, OFFSET -32768..32767 (0.01 °C)";
            return std::nullopt;
        }
        return make({
          .perCount
          = TipReading::PerCount{  static_cast<std::uint16_t>(*q15), TipReading::centiDegCQ15},
          .offset = TipReading::Offset{static_cast<std::int16_t>(*offset),    TipReading::centiDegC}
        });
    }
    auto const point
      = [](std::string_view p) -> std::optional<std::pair<std::int64_t, std::int64_t>> {
        auto const at = p.find('@');
        if(at == std::string_view::npos) { return std::nullopt; }
        auto const c = parseFixed(p.substr(0, at), 0);
        auto const t = parseFixed(p.substr(at + 1), 2);
        if(!c || !t || *c < 0 || *c > 0xFFFF) { return std::nullopt; }
        return std::pair<std::int64_t, std::int64_t>{*c, *t};
    };
    auto const p1 = point(first);
    auto const p2 = point(second);
    if(!p1 || !p2 || p1->first == p2->first) {
        why
          = "COUNT@DEGC,COUNT@DEGC: two different counts 0..65535, temperatures with up to two "
            "decimals";
        return std::nullopt;
    }
    auto const [c1, t1] = *p1;
    auto const [c2, t2] = *p2;
    // the gain to the nearest 2^-15 of 0.01 °C, then the offset that puts the first point on its temperature
    auto const num = (t2 - t1) * 32'768;
    auto const den = c2 - c1;
    auto const q15 = (num >= 0) == (den > 0) ? (num + den / 2) / den : (num - den / 2) / den;
    if(q15 < 0 || q15 > 0xFFFF) {
        why = "the points give a gain outside 0..65535 / 2^15 of 0.01 °C a count";
        return std::nullopt;
    }
    auto const offset = t1 - ((c1 * q15 + 16'384) >> 15);
    if(offset < INT16_MIN || offset > INT16_MAX) {
        why = "the points give an offset beyond +-327 °C";
        return std::nullopt;
    }
    TipReading::Calibration const c{
      .perCount = TipReading::PerCount{  static_cast<std::uint16_t>(q15), TipReading::centiDegCQ15},
      .offset   = TipReading::Offset{static_cast<std::int16_t>(offset),    TipReading::centiDegC}
    };
    if(!TipReading::valid(c)) {
        why = "outside what the station takes: " + formatPerCount(c.perCount)
            + " °C a count (allowed " + formatPerCount(TipReading::minPerCount) + ".."
            + formatPerCount(TipReading::maxPerCount) + "), offset " + formatOffset(c.offset)
            + " °C (allowed +-" + formatOffset(TipReading::maxOffset) + ")";
        return std::nullopt;
    }
    return make(c);
}

/// What the debug page asks of an output: nothing (the station's own level), or forced low or high.
enum class Asked : std::uint8_t { station, low, high };

/// The debug page's hand control of the outputs (ForceOutputs, remote/Outputs.hpp): what this tui forces, and when it
/// sends that again. While it forces any, the same ForceOutputs goes out every `every` with a `hold` of 2 s (dominic,
/// 2026-11-07): a tui that dies, hangs or loses its link leaves the station releasing everything within 2 s (dead
/// man), and nothing needs the station's 10 s maximum. A repeated ForceOutputs restarts the hold and rewrites the same
/// levels (Temp::force: forcedUntil from now, the released bits - none - to idle, the forced ones as before), so the
/// keepalive does not glitch a pin. Each ForceOutputs replaces the whole force: every one carries all forced bits.
/// Two outputs take two clicks to go high (the first arms, any other action disarms): select48V (48 V on the tip) and
/// tipComSw (with tip 1 selected it heats the tip at full power; dominic, 2026-11-07).
class HandControl {
public:
    static constexpr Protocol::Millis16        hold{2000};
    static constexpr std::chrono::milliseconds every{1000};
    static constexpr std::size_t               select48VIndex
      = static_cast<std::size_t>(std::countr_zero(unsigned{Protocol::select48V}));
    static constexpr std::size_t tipComSwIndex
      = static_cast<std::size_t>(std::countr_zero(unsigned{Protocol::tipComSw}));

    /// Output i to `to` takes a second click.
    [[nodiscard]] static constexpr bool confirms(std::size_t i,
                                                 Asked       to) {
        return to == Asked::high && (i == select48VIndex || i == tipComSwIndex);
    }

    enum class Change : std::uint8_t { none, armed, send };

    [[nodiscard]] Asked asked(std::size_t i) const {
        auto const bit = static_cast<std::uint16_t>(1U << i);
        if((mask_ & bit) == 0) { return Asked::station; }
        return (values_ & bit) != 0 ? Asked::high : Asked::low;
    }

    [[nodiscard]] std::uint16_t mask() const { return mask_; }

    [[nodiscard]] std::uint16_t values() const { return values_; }

    [[nodiscard]] bool forcing() const { return mask_ != 0; }

    /// The connector the station heats (its tunable): what its outputs are while nothing forces them.
    void setChannel(std::uint8_t c) { idle_ = Protocol::idleOutputs(c); }

    /// The tip heats at full power by what is forced: tipComSw high with a tip switch closed (forced, or as the
    /// station keeps it).
    [[nodiscard]] bool heats() const {
        auto const pins = static_cast<std::uint16_t>((idle_ & ~mask_) | values_);
        return (pins & Protocol::tipComSw) != 0 && (pins & Protocol::tipSwitches) != 0;
    }

    [[nodiscard]] bool armed() const { return armed_.has_value(); }

    /// Output i's next click sends it high.
    [[nodiscard]] bool armedFor(std::size_t i) const { return armed_ == i; }

    /// Output i's next level: not forced - the other one than the station keeps it at when it does not heat
    /// (Protocol::idleOutputs: the level every unforced output has while any is forced, but SleepSw's); forced - the
    /// other one.
    [[nodiscard]] Asked next(std::size_t i) const {
        auto const bit  = static_cast<std::uint16_t>(1U << i);
        auto const now  = asked(i);
        bool const idle = (idle_ & bit) != 0;
        if(now == Asked::station) { return idle ? Asked::low : Asked::high; }
        return now == Asked::high ? Asked::low : Asked::high;
    }

    /// A click on output i's toggle: to next(i); select48V and tipComSw high only on a second click in a row.
    Change toggle(std::size_t i) {
        if(i >= outputNames.size()) { return Change::none; }
        auto const to = next(i);
        if(confirms(i, to) && armed_ != i) {
            armed_ = i;
            return Change::armed;
        }
        armed_.reset();
        set(i, to);
        return Change::send;
    }

    /// Output i back to the station's own level (the others stay forced).
    Change free(std::size_t i) {
        armed_.reset();
        if(i >= outputNames.size() || asked(i) == Asked::station) { return Change::none; }
        set(i, Asked::station);
        return Change::send;
    }

    void disarm() { armed_.reset(); }

    /// Nothing forced any more (sent mask 0, refused, link or station gone).
    void drop() {
        mask_   = 0;
        values_ = 0;
        armed_.reset();
        sentAt_.reset();
    }

    /// The keepalive is due: something forced and `every` since the last send.
    [[nodiscard]] bool due(TimePoint now) const {
        return forcing() && (!sentAt_ || now - *sentAt_ >= every);
    }

    void sent(TimePoint now) { sentAt_ = now; }

    [[nodiscard]] std::optional<TimePoint> const& sentAt() const { return sentAt_; }

    /// What `mask_`/`values_` mean, for an answer: "tipComSw ON, tip1Sw off" ("nothing").
    [[nodiscard]] std::string describe() const {
        std::string text;
        for(std::size_t i = 0; i < outputNames.size(); ++i) {
            auto const a = asked(i);
            if(a == Asked::station) { continue; }
            if(!text.empty()) { text += ", "; }
            text += std::string{outputNames[i]} + (a == Asked::high ? " ON" : " off");
        }
        return text.empty() ? std::string{"nothing"} : text;
    }

private:
    void set(std::size_t i,
             Asked       a) {
        auto const bit = static_cast<std::uint16_t>(1U << i);
        mask_   = static_cast<std::uint16_t>(a == Asked::station ? mask_ & ~bit : mask_ | bit);
        values_ = static_cast<std::uint16_t>(a == Asked::high ? values_ | bit : values_ & ~bit);
    }

    std::uint16_t              idle_{Protocol::idleOutputs(1)};
    std::uint16_t              mask_{};
    std::uint16_t              values_{};
    std::optional<std::size_t> armed_;   // the output whose next click sends it high
    std::optional<TimePoint>   sentAt_;
};

/// One output's row on the debug page: what the tui asks, what the station says it forces, the pin read back.
struct OutputRow {
    std::string_view name;
    std::string_view pin;
    std::string_view part;
    Asked            asked{Asked::station};
    bool             armed{};       ///< select48V / tipComSw: the next click sends it high
    std::string      askedText;     ///< "station", "ON", "off", "click: 48 V!", "click: heat!"
    std::string      stationText;   ///< "forced" / "own" / "-" (no Status yet)
    std::string      levelText;     ///< "high" / "low" / "-"
    bool             mismatch{};    ///< the tui forces a level the pin does not read back (yet)
};

/// A heat current's peak in A.
inline double peakAmps(Protocol::HeatCurrent const& c) {
    return c.peak.in<double>(Protocol::si::ampere).numerical_value_in(Protocol::si::ampere);
}

using Watts = mp_units::quantity<Protocol::si::watt, double>;

/// The mean heating power over `halfCycles` half-cycles of which `c`'s heated: a full sine half-wave each, the current
/// as measured, the voltage the winding's nominal one (24 or 48 V: the station does not measure it).
inline Watts heatPower(Protocol::HeatCurrent const& c,
                       bool                         supply48,
                       unsigned                     halfCycles) {
    if(halfCycles == 0) { return {}; }
    double const volts = supply48 ? 48.0 : 24.0;
    return volts * peakAmps(c) / std::numbers::sqrt2 * c.halfCycles / halfCycles
         * Protocol::si::watt;
}

/// One Telemetry as the graphs keep it.
struct Sample {
    Protocol::DeciDegC      tip;
    Protocol::DeciDegC      tipMin;
    Protocol::DeciDegC      tipMax;
    Protocol::DeciDegC      setpoint;
    Protocol::HalfCycles100 pid;
    std::uint8_t            halfCycles;
    std::uint8_t            heatedCycles;
    // tweezers' arm B: tipB none without them
    std::optional<Protocol::DeciDegC>    tipB{};
    Protocol::HalfCycles100              pidB{};
    std::array<Protocol::HeatCurrent, 2> current{};   ///< the one tip's or arm A's, arm B's
    bool                                 supply48{};
};

/// Something that happened, for the event list.
struct Event {
    Protocol::Uptime at;   ///< the station's clock
    std::string      text;
    std::string      cls;   ///< "bad", "warn", "good" or ""

    bool operator==(Event const&) const = default;
};

inline constexpr std::size_t eventsKept = 100;

/// How long a tip takes to its setpoint: from a rise of the setpoint until the reading is within `reached` of it.
class HeatUp {
public:
    static constexpr int leastDegrees   = 20;   // a smaller step is not worth a line
    static constexpr int reachedDegrees = 5;

    struct Done {
        Protocol::DeciDegC            from;
        Protocol::DeciDegC            to;
        std::chrono::duration<double> took;
    };

    /// Not heating now: the next reading without that begins anew.
    void drop() {
        startedAt_.reset();
        setpoint_ = Protocol::DeciDegC{};
    }

    std::optional<Done> update(Protocol::DeciDegC tip,
                               Protocol::DeciDegC setpoint,
                               TimePoint          now) {
        if(setpoint != setpoint_) {
            startedAt_.reset();
            if(setpoint - tip >= degreesDiff(leastDegrees)) {
                startedAt_ = now;
                from_      = tip;
            }
            setpoint_ = setpoint;
        }
        if(!startedAt_ || setpoint - tip > degreesDiff(reachedDegrees)) { return std::nullopt; }
        Done const d{.from = from_, .to = setpoint, .took = now - *startedAt_};
        startedAt_.reset();
        return d;
    }

private:
    Protocol::DeciDegC       setpoint_{};
    Protocol::DeciDegC       from_{};
    std::optional<TimePoint> startedAt_;
};

class Model {
public:
    // -- the link ----------------------------------------------------------------------------

    // A change of the connection ends the hand control: the station released by itself within the hold meanwhile,
    // and nothing is forced again without a click.

    void linkMissing(std::string path) {
        connected_ = false;
        refused_   = false;
        path_      = std::move(path);
        handGone("the link went");
    }

    void linkRefused(std::string path) {
        connected_ = false;
        refused_   = true;
        path_      = std::move(path);
        handGone("the link went");
    }

    void linkUp(std::string path,
                TimePoint   now) {
        connected_  = true;
        refused_    = false;
        path_       = std::move(path);
        upAt_       = now;
        lastReport_ = std::nullopt;
        handGone("the link came up again");
    }

    [[nodiscard]] LinkState link(TimePoint now) const {
        if(!connected_) { return refused_ ? LinkState::refused : LinkState::missing; }
        if(!lastReport_) { return now - upAt_ > silence ? LinkState::silent : LinkState::waiting; }
        return now - *lastReport_ > silence ? LinkState::silent : LinkState::live;
    }

    [[nodiscard]] std::string const& path() const { return path_; }

    // -- reports -----------------------------------------------------------------------------

    void apply(Protocol::Report const& report,
               TimePoint               now) {
        lastReport_ = now;
        ++reports_;
        std::visit([&](auto const& r) { take(r, now); }, report);
    }

    [[nodiscard]] std::optional<Protocol::Status> const& status() const { return status_; }

    [[nodiscard]] std::optional<Protocol::Diagnostics> const& diagnostics() const {
        return diagnostics_;
    }

    [[nodiscard]] std::optional<Remote::Values> const& tunables() const { return tunables_; }

    /// What the station's EEPROM emulation holds: what a reset brings back.
    [[nodiscard]] std::optional<Remote::Values> const& stored() const { return stored_; }

    /// Tunable `i` is in use but not stored: a reset would lose it.
    [[nodiscard]] bool unsaved(std::size_t i) const {
        return tunables_ && stored_ && Remote::rawAt(*tunables_, i) != Remote::rawAt(*stored_, i);
    }

    [[nodiscard]] std::size_t unsavedCount() const {
        std::size_t n = 0;
        for(std::size_t i = 0; i < Remote::count; ++i) { n += unsaved(i) ? 1U : 0U; }
        return n;
    }

    [[nodiscard]] std::optional<Protocol::Telemetry> const& telemetry() const { return telemetry_; }

    /// The tip calibration the station converts with.
    [[nodiscard]] std::optional<Protocol::TipCalibration> const& calibration() const {
        return calibration_;
    }

    [[nodiscard]] std::deque<Sample> const& history() const { return history_; }

    /// What the station knows about the tools plugged in.
    [[nodiscard]] std::optional<Protocol::Tools> const& tools() const { return tools_; }

    /// What happened, the newest first.
    [[nodiscard]] std::deque<Event> const& events() const { return events_; }

    /// Tweezers are heated: two temperatures.
    [[nodiscard]] bool twoArms() const { return telemetry_ && telemetry_->armB; }

    /// Nothing heats whatever the setpoint says: the gains in use are 0.
    [[nodiscard]] bool gainsAreZero() const {
        return tunables_ && Remote::rawAt(*tunables_, Remote::kp) == 0
            && Remote::rawAt(*tunables_, Remote::ki) == 0;
    }

    /// The connector to heat, as its tunable (Tools.hpp selectionWarning first: it can start to heat).
    [[nodiscard]] std::optional<Protocol::SetTunable> selectChannel(std::uint8_t selection) {
        if(selection < 1 || selection > Protocol::selections) { return std::nullopt; }
        return set(Remote::channel, selection);
    }

    /// Station resets seen (uptime went back) since the remote started, and when the last was.
    [[nodiscard]] unsigned resets() const { return resets_; }

    [[nodiscard]] std::optional<TimePoint> const& lastReset() const { return lastReset_; }

    [[nodiscard]] std::uint64_t reports() const { return reports_; }

    [[nodiscard]] bool latched() const {
        return status_ && (status_->flags & Protocol::Flag::latched) != 0;
    }

    // -- commands ----------------------------------------------------------------------------

    /// The next command's sequence number, noted as sent with `what` until its Ack comes.
    std::uint16_t nextSeq(std::string what) {
        ++seq_;
        if(seq_ == 0) { seq_ = 1; }   // 0 is the link's own Get
        pendingSeq_  = seq_;
        pendingWhat_ = std::move(what);
        answer_      = "sent: " + pendingWhat_;
        return seq_;
    }

    /// What became of the last command: "sent: ...", "kp = 0.400: ok", ...
    [[nodiscard]] std::string const& answer() const { return answer_; }

    [[nodiscard]] bool answerBad() const { return answerBad_; }

    // -- the debug page: the outputs by hand (HandControl) ----------------------------------------------------

    [[nodiscard]] HandControl const& hand() const { return hand_; }

    /// A click on output i's toggle: the ForceOutputs to send (nullopt: only armed, or nothing to do).
    [[nodiscard]] std::optional<Protocol::ForceOutputs> handToggle(std::size_t i,
                                                                   TimePoint   now) {
        auto const change = hand_.toggle(i);
        if(change == HandControl::Change::armed) {
            handAnswer_    = i == HandControl::select48VIndex
                             ? "select48V: click again (or Space) to put 48 V on the tip"
                             : "tipComSw: click again (or Space) to close the heater circuit - the "
                               "tip heats at full power";
            handAnswerBad_ = true;
        }
        return change == HandControl::Change::send ? handSend(now, hand_.describe()) : std::nullopt;
    }

    /// Output i back to the station's own level.
    [[nodiscard]] std::optional<Protocol::ForceOutputs> handFree(std::size_t i,
                                                                 TimePoint   now) {
        return hand_.free(i) == HandControl::Change::send ? handSend(now, hand_.describe())
                                                          : std::nullopt;
    }

    /// Everything released (mask 0): leaving the debug page, quitting, "Release all". Sent when this tui forces any,
    /// or the station says one is forced and no release went out in the last second (a --dump force= of another).
    [[nodiscard]] std::optional<Protocol::ForceOutputs> handRelease(TimePoint        now,
                                                                    std::string_view why) {
        bool const stationForces = status_ && status_->forced != 0;
        bool const recently      = releasedAt_ && now - *releasedAt_ < HandControl::every;
        if(!hand_.forcing() && (!stationForces || recently)) {
            hand_.disarm();
            return std::nullopt;
        }
        hand_.drop();
        releasedAt_ = now;
        return handCommand(std::string{"release all ("} + std::string{why} + ")");
    }

    /// The keepalive, at every tick: the same ForceOutputs once `every` passed; nothing while nothing is forced. A
    /// link that is not live ends it (the station releases by itself within the hold).
    [[nodiscard]] std::optional<Protocol::ForceOutputs> handDue(TimePoint now) {
        if(!hand_.forcing()) { return std::nullopt; }
        if(link(now) != LinkState::live) {
            handGone("the link is not live");
            return std::nullopt;
        }
        if(!hand_.due(now)) { return std::nullopt; }
        ++kept_;
        hand_.sent(now);
        auto c = handCommand("");
        return c;
    }

    /// A hand command that could not be written (no link): nothing is forced by this tui.
    void handNotSent() {
        hand_.drop();
        handAnswer_    = "not sent: no link - nothing forced by this tui";
        handAnswerBad_ = true;
    }

    void disarm() { hand_.disarm(); }

    /// What became of the last change by hand ("tipComSw ON: ok", a refusal and why).
    [[nodiscard]] std::string const& handAnswer() const { return handAnswer_; }

    [[nodiscard]] bool handAnswerBad() const { return handAnswerBad_; }

    /// Keepalives sent since the last change by hand.
    [[nodiscard]] unsigned kept() const { return kept_; }

    /// Output i as the debug page shows it.
    [[nodiscard]] OutputRow outputRow(std::size_t i) const {
        OutputRow r;
        r.name         = outputNames[i];
        r.pin          = outputPins[i];
        r.part         = outputParts[i];
        auto const bit = static_cast<std::uint16_t>(1U << i);
        r.asked        = hand_.asked(i);
        r.armed        = hand_.armedFor(i);
        r.askedText = r.armed ? (i == HandControl::select48VIndex ? "click: 48 V!" : "click: heat!")
                    : r.asked == Asked::high ? "ON"
                    : r.asked == Asked::low  ? "off"
                                             : "station";
        if(!status_) {
            r.stationText = "-";
            r.levelText   = "-";
            return r;
        }
        bool const high = (status_->outputs & bit) != 0;
        r.stationText   = (status_->forced & bit) != 0 ? "forced" : "own";
        r.levelText     = high ? "high" : "low";
        r.mismatch      = r.asked != Asked::station && high != (r.asked == Asked::high);
        return r;
    }

    // -- what a fault can mean (Suspects.hpp) ------------------------------------------------------------------

    /// Er9's safe state did not stop the current: from the second Diagnostics with `stuck` on (the first still holds
    /// the half-cycles before the trip), an unheated polarity's mean at or above offCurrentLimit - TIP1_SW conducts
    /// too. Kept until the station resets: the current may stop only because the tip was pulled.
    [[nodiscard]] std::optional<Protocol::MilliAmps16> const& backupFail() const {
        return backupFail_;
    }

    /// The connector the station heats; 1 until it said.
    [[nodiscard]] std::uint8_t channel() const {
        return tunables_ ? Protocol::channelNumber(tunables_->channel) : std::uint8_t{1};
    }

    [[nodiscard]] Suspects suspects() const {
        return Tui::suspects(status_, diagnostics_, backupFail_, channel());
    }

    // -- the tunables editor -----------------------------------------------------------------

    [[nodiscard]] std::size_t selected() const { return selected_; }

    void select(int delta) {
        auto const n = static_cast<int>(Remote::count);
        selected_ = static_cast<std::size_t>(((static_cast<int>(selected_) + delta) % n + n) % n);
    }

    void selectIndex(std::size_t i) {
        if(i < Remote::count) { selected_ = i; }
    }

    /// The selected tunable moved `steps` arrow presses from what the station uses; nullopt before
    /// the station said what it uses.
    [[nodiscard]] std::optional<Protocol::SetTunable> step(int steps) {
        if(!tunables_) { return std::nullopt; }
        auto const info  = Remote::view(selected_);
        auto const value = std::clamp(Remote::rawAt(*tunables_, selected_) + steps * info.step,
                                      info.min,
                                      info.max);
        return set(selected_, value);
    }

    /// Every tunable but the solder temperature back to its default, in RAM (a reset brings back
    /// what is stored).
    [[nodiscard]] Protocol::ResetTunables defaults() {
        return {nextSeq("every tunable but the solder temp to its default (RAM)")};
    }

    /// The defaults into the flash too: undoes a stored bad set. Two commands, sent in this order; the
    /// answer shown is the store's.
    [[nodiscard]] std::array<Protocol::Command,
                             2>
    defaultsToFlash() {
        Protocol::Command const reset{Protocol::ResetTunables{nextSeq("defaults")}};
        Protocol::Command const store{
          Protocol::StoreTunables{nextSeq("defaults stored (all but the solder temp)")}};
        return {reset, store};
    }

    /// Every tunable in use into the station's flash.
    [[nodiscard]] Protocol::StoreTunables store() { return {nextSeq("store every tunable")}; }

    [[nodiscard]] std::optional<Protocol::SetTunable> toDefault() {
        return set(selected_, Remote::view(selected_).fallback);
    }

    /// A typed value for the selected tunable, in its shown unit ("0.4" for kp); nullopt with
    /// entryError() saying why.
    [[nodiscard]] std::optional<Protocol::SetTunable> typed(std::string_view text) {
        auto const info  = Remote::view(selected_);
        auto const value = parseFixed(text, info.decimals);
        if(!value) {
            entryError_ = "not a number with up to " + std::to_string(info.decimals) + " decimals";
            return std::nullopt;
        }
        if(*value < info.min || *value > info.max) {
            entryError_ = "outside " + formatFixed(info.min, info.decimals) + " .. "
                        + formatFixed(info.max, info.decimals);
            return std::nullopt;
        }
        entryError_.clear();
        return set(selected_, *value);
    }

    [[nodiscard]] std::string const& entryError() const { return entryError_; }

    // -- --dump ------------------------------------------------------------------------------

    /// One line per report, for scripts and the end-to-end test.
    static std::string dumpLine(Protocol::Report const& report) {
        char line[512];
        if(auto const* t = std::get_if<Protocol::Telemetry>(&report)) {
            std::snprintf(line,
                          sizeof(line),
                          "telemetry tip=%s min=%s max=%s set=%s pid=%s heated=%u/%u raw=%u cur=%u",
                          deciC(t->tip).c_str(),
                          deciC(t->tipMin).c_str(),
                          deciC(t->tipMax).c_str(),
                          deciC(t->setpoint).c_str(),
                          formatPid(t->pid).c_str(),
                          unsigned{t->heatedCycles},
                          unsigned{t->halfCycles},
                          unsigned{t->rawTemp},
                          unsigned{t->rawCurrent});
            // the heated half-cycles' mean peak current and how many ("+": at the ADC's end, more than it says)
            auto const peak = [](Protocol::HeatCurrent const& c) {
                return std::format("{:.2f}{}/{}", peakAmps(c), c.clipped ? "+" : "", c.halfCycles);
            };
            auto text = std::string{line} + " peak=" + peak(t->current);
            if(t->armB) {
                text += " tipB=" + deciC(t->armB->tip) + " pidB=" + formatPid(t->armB->pid)
                      + " peakB=" + peak(t->armB->current);
            }
            return text;
        }
        if(auto const* s = std::get_if<Protocol::Status>(&report)) {
            std::snprintf(line,
                          sizeof(line),
                          "status state=%s adc=%s flags=0x%02x preset=%u led=%s show='%s'%s "
                          "sound=%s uptime=%llu "
                          "latchIn=%u tipFault=%u forced=%s out=%s",
                          std::string{name(s->state)}.c_str(),
                          std::string{name(s->adc)}.c_str(),
                          unsigned{s->flags},
                          wholeDegrees(s->preset),
                          std::string{name(s->front.led)}.c_str(),
                          digits(s->front).c_str(),
                          s->front.blink ? "(blinks)" : "",
                          std::string{name(s->sound)}.c_str(),
                          static_cast<unsigned long long>(s->uptime.count()),
                          unsigned{s->latchIn.count()},
                          unsigned{s->tipFault},
                          outputList(s->forced).c_str(),
                          outputList(s->outputs).c_str());
        } else if(auto const* d = std::get_if<Protocol::Diagnostics>(&report)) {
            std::snprintf(
              line,
              sizeof(line),
              "diagnostics mains=%u/%u trafo=%s reset=%s fuses=%d eeprom=%u%s maxTurn=%u adc=%u "
              "probe=%u/%u/%u/%u uart=%u/%u/%u/%u",
              unsigned{d->mainsHalfPeriod[0].count()},
              unsigned{d->mainsHalfPeriod[1].count()},
              d->transformer ? deciC(*d->transformer).c_str() : "-",
              std::string{name(d->resetCause)}.c_str(),
              d->fusesOk ? 1 : 0,
              wholeDegrees(d->eeprom),
              d->eepromPending ? "(pending)" : "",
              d->maxTurn.count(),
              d->adcConversions,
              d->probe.framesIn,
              d->probe.framesOut,
              unsigned{d->probe.badBytes},
              unsigned{d->probe.dropped},
              d->uart.framesIn,
              d->uart.framesOut,
              unsigned{d->uart.badBytes},
              unsigned{d->uart.dropped});
            std::string text{line};
            auto const  off = [](Protocol::OffCurrent const& o) {
                return std::to_string(milliAmps(o.mean)) + "/"
                     + std::to_string(milliAmps(o.extreme)) + "/" + std::to_string(o.halfCycles);
            };
            text += " off=+" + off(d->offCurrent[0]) + ",-" + off(d->offCurrent[1]);
            if(d->stuck) {
                text += " stuck=" + std::to_string(milliAmps(d->stuck->current))
                      + (d->stuck->positive ? "@+" : "@-") + ":"
                      + std::to_string(d->stuck->runPositive) + "/"
                      + std::to_string(d->stuck->runNegative)
                      + " stuckOut=" + outputList(d->stuck->outputs)
                      + " stuckForced=" + outputList(d->stuck->forced);
            } else {
                text += " stuck=-";
            }
            return text;
        } else if(auto const* v = std::get_if<Protocol::Tunables>(&report)) {
            std::string text = "tunables";
            for(std::size_t i = 0; i < Remote::count; ++i) {
                text += ' ';
                text += Remote::view(i).name;
                text += '=';
                text += formatFixed(Remote::rawAt(v->values, i), Remote::view(i).decimals);
            }
            text += " unsaved=";
            bool any = false;
            for(std::size_t i = 0; i < Remote::count; ++i) {
                if(Remote::rawAt(v->values, i) == Remote::rawAt(v->stored, i)) { continue; }
                if(any) { text += ','; }
                text += Remote::view(i).name;
                any = true;
            }
            if(!any) { text += '-'; }
            return text;
        } else if(auto const* c = std::get_if<Protocol::TipCalibration>(&report)) {
            std::snprintf(line,
                          sizeof(line),
                          "calibration perCountQ15=%u (%s °C/count) offset=%s °C calibrated=%d "
                          "pending=%d",
                          unsigned{c->value.perCount.numerical_value_in(TipReading::centiDegCQ15)},
                          formatPerCount(c->value.perCount).c_str(),
                          formatOffset(c->value.offset).c_str(),
                          c->calibrated ? 1 : 0,
                          c->pending ? 1 : 0);
        } else if(auto const* w = std::get_if<Protocol::Tools>(&report)) {
            return toolsLine(*w);
        } else if(auto const* a = std::get_if<Protocol::Ack>(&report)) {
            std::snprintf(line,
                          sizeof(line),
                          "ack seq=%u %s",
                          unsigned{a->seq},
                          std::string{name(a->code)}.c_str());
        }
        return line;
    }

private:
    std::optional<Protocol::SetTunable> set(std::size_t  index,
                                            std::int32_t value) {
        auto const info = Remote::view(index);
        auto const seq
          = nextSeq(std::string{info.name} + " = " + formatFixed(value, info.decimals));
        return Protocol::SetTunable{.seq = seq, .value = Remote::tunableAt(index, value)};
    }

    void event(std::string text,
               std::string cls = "") {
        events_.push_front(Event{.at   = status_ ? status_->uptime : Protocol::Uptime{},
                                 .text = std::move(text),
                                 .cls  = std::move(cls)});
        while(events_.size() > eventsKept) { events_.pop_back(); }
    }

    /// The heat-up times: not while a fault holds the heater or nothing is plugged in.
    void heatUps(Protocol::Telemetry const& t,
                 TimePoint                  now) {
        if((status_ && status_->tipFault != 0) || gainsAreZero()) {
            for(auto& h : heatUp_) { h.drop(); }
            return;
        }
        auto const one = [&](HeatUp& h, Protocol::DeciDegC tip, std::string_view who) {
            if(auto const d = h.update(tip, t.setpoint, now)) {
                event(std::format("{}{:.0f} to {:.0f} °C in {:.1f} s",
                                  who,
                                  degrees(d->from),
                                  degrees(d->to),
                                  d->took.count()),
                      "good");
            }
        };
        one(heatUp_[0], t.tip, t.armB ? "arm A: " : "");
        if(t.armB) { one(heatUp_[1], t.armB->tip, "arm B: "); }
    }

    void take(Protocol::Tools const& t,
              TimePoint) {
        auto const was = tools_;
        tools_         = t;
        if(!was || was->selected != t.selected) {
            event(std::format("CH{} {} selected", t.selected, connectorName(t.selected)));
            if(was) { return; }   // its state starts anew
        }
        using Protocol::Socket;
        auto const plugged = [&](std::string_view where, Socket before, Socket now) {
            if(now == before || now == Socket::unknown) { return; }
            if(now == Socket::tool) {
                event(std::format("{}: a tool", where));
            } else if(before == Socket::tool) {
                event(std::format("{}: empty", where));
            }
        };
        for(std::uint8_t c = 1; c <= Protocol::channels; ++c) {
            bool const armA
              = t.selected == Protocol::tweezers && c == Protocol::connector(t.selected);
            plugged(armA ? std::string{"J9 arm A"} : std::string{connectorName(c)},
                    was ? was->sockets[c - 1U] : Socket::unknown,
                    t.sockets[c - 1U]);
        }
        if(t.selected == Protocol::tweezers) {
            plugged("J9 arm B", was ? was->armB : Socket::unknown, t.armB);
            return;
        }
        if(t.type != (was ? was->type : Cartridge::Type::unknown)
           && t.type != Cartridge::Type::unknown)
        {
            event(std::format("{}: a {} (drew {})",
                              connectorName(t.selected),
                              Cartridge::name(t.type),
                              amps(t.namedBy)),
                  "good");
        }
        if(t.supply48 != (was && was->supply48)) { event(t.supply48 ? "48 V on" : "back to 24 V"); }
    }

    void take(Protocol::Telemetry const& t,
              TimePoint                  now) {
        telemetry_ = t;
        heatUps(t, now);
        history_.push_back(Sample{
          .tip          = t.tip,
          .tipMin       = t.tipMin,
          .tipMax       = t.tipMax,
          .setpoint     = t.setpoint,
          .pid          = t.pid,
          .halfCycles   = t.halfCycles,
          .heatedCycles = t.heatedCycles,
          .tipB         = t.armB ? std::optional{t.armB->tip}
                      : std::nullopt,
          .pidB         = t.armB ? t.armB->pid : Protocol::HalfCycles100{},
          .current      = {t.current, t.armB ? t.armB->current : Protocol::HeatCurrent{}},
          .supply48     = tools_ && tools_->supply48
        });
        while(history_.size() > historyLength) { history_.pop_front(); }
    }

    void take(Protocol::Status const& s,
              TimePoint               now) {
        if(status_ && s.uptime < status_->uptime) {
            ++resets_;
            lastReset_ = now;
            history_.clear();
            handGone("the station reset");
            stuckDiagnostics_ = 0;
            backupFail_.reset();
            tools_.reset();
            heatUp_ = {};
            status_ = s;
            event("the station started again", "warn");
            return;
        }
        auto const was = status_;
        status_        = s;
        if(was && was->state != s.state) {
            event(std::format("{} -> {}", name(was->state), name(s.state)));
        }
        auto const before = was ? was->tipFault : std::uint8_t{0};
        if(s.tipFault == before) { return; }
        if(s.tipFault != 0) {
            // the name and what it says, without what to do (the SUSPECTS card has it)
            std::string text{tipFaultText(s.tipFault)};
            event(text.substr(0, text.find_first_of(":(;")),
                  (s.flags & Protocol::Flag::tipNotHeating) != 0 ? "bad" : "warn");
        } else {
            event(std::format("Er{} is gone", before), "good");
        }
    }

    void take(Protocol::Diagnostics const& d,
              TimePoint) {
        diagnostics_ = d;
        if(!d.stuck) {
            stuckDiagnostics_ = 0;
            return;
        }
        ++stuckDiagnostics_;
        if(stuckDiagnostics_ < 2 || backupFail_) { return; }
        for(auto const& o : d.offCurrent) {
            if(o.halfCycles != 0 && std::abs(milliAmps(o.mean)) >= milliAmps(offCurrentLimit)) {
                backupFail_ = o.mean;
                return;
            }
        }
    }

    void take(Protocol::Tunables const& t,
              TimePoint) {
        tunables_ = t.values;
        hand_.setChannel(channel());
        stored_ = t.stored;
    }

    void take(Protocol::TipCalibration const& c,
              TimePoint) {
        calibration_ = c;
    }

    void take(Protocol::Ack const& a,
              TimePoint) {
        if(a.seq != 0 && a.seq == handSeq_) {
            takeHand(a);
            return;
        }
        if(a.seq == 0 || a.seq != pendingSeq_) { return; }   // the link's own Get, or an old one
        answer_     = pendingWhat_ + ": " + std::string{name(a.code)};
        answerBad_  = a.code == Protocol::Ack::Code::refused
                   || a.code == Protocol::Ack::Code::badIndex
                   || a.code == Protocol::Ack::Code::storePending
                   || a.code == Protocol::Ack::Code::outOfRange;
        pendingSeq_ = 0;
    }

    /// A ForceOutputs of what hand_ holds now (mask 0 after a drop), its own sequence number: its Ack goes to
    /// the debug page's answer, not to the tunables' one. `what` non-empty: a change - the answer says it.
    Protocol::ForceOutputs handCommand(std::string what) {
        ++seq_;
        if(seq_ == 0) { seq_ = 1; }
        handSeq_ = seq_;
        if(!what.empty()) {
            handWhat_      = std::move(what);
            handAnswer_    = "sent: " + handWhat_;
            handAnswerBad_ = false;
        }
        return Protocol::ForceOutputs{.seq    = seq_,
                                      .mask   = hand_.mask(),
                                      .values = hand_.values(),
                                      .hold   = HandControl::hold};
    }

    std::optional<Protocol::ForceOutputs> handSend(TimePoint   now,
                                                   std::string what) {
        kept_ = 0;
        hand_.sent(now);
        if(!hand_.forcing()) { releasedAt_ = now; }
        return handCommand(std::move(what));
    }

    /// The station's answer to the last hand command. Refused (latched, the transformer limit): nothing is forced
    /// - the tui forgets what it asked and says why, it does not send it again.
    void takeHand(Protocol::Ack const& a) {
        using Code = Protocol::Ack::Code;
        handSeq_   = 0;
        if(a.code == Code::ok || a.code == Code::clamped) {
            if(!handWhat_.empty()) { handAnswer_ = handWhat_ + ": ok"; }
            handAnswerBad_ = false;
            return;
        }
        std::string why
          = a.code == Code::badIndex ? "an output the station does not have" : "refused";
        if(a.code == Code::refused && status_) {
            if((status_->flags & Protocol::Flag::latched) != 0) {
                why = "refused: the station is latched (power-cycle it)";
            } else if((status_->flags & Protocol::Flag::transformerHot) != 0) {
                why = "refused: the transformer limit holds the heater off";
            }
        }
        handAnswer_    = (handWhat_.empty() ? std::string{"forcing"} : handWhat_) + ": " + why
                       + (hand_.forcing() ? " - nothing forced by this tui any more" : "");
        handAnswerBad_ = true;
        hand_.drop();
    }

    /// The hand control ends without a click: says so when it held something.
    void handGone(std::string_view why) {
        if(!hand_.forcing()) {
            hand_.disarm();
            return;
        }
        hand_.drop();
        handAnswer_
          = std::string{why} + ": stopped forcing (the station releases by itself within 2 s)";
        handAnswerBad_ = true;
    }

    bool                     connected_{};
    bool                     refused_{};
    std::string              path_;
    TimePoint                upAt_{};
    std::optional<TimePoint> lastReport_;
    std::uint64_t            reports_{};

    std::optional<Protocol::Status>         status_;
    std::optional<Protocol::Diagnostics>    diagnostics_;
    std::optional<Remote::Values>           tunables_;
    std::optional<Remote::Values>           stored_;
    std::optional<Protocol::Telemetry>      telemetry_;
    std::optional<Protocol::TipCalibration> calibration_;
    std::deque<Sample>                      history_;
    std::optional<Protocol::Tools>          tools_;
    std::deque<Event>                       events_;
    std::array<HeatUp, 2>                   heatUp_{};
    unsigned                                resets_{};
    std::optional<TimePoint>                lastReset_;

    std::uint16_t seq_{};
    std::uint16_t pendingSeq_{};
    std::string   pendingWhat_;
    std::string   answer_;
    bool          answerBad_{};
    std::size_t   selected_{};
    std::string   entryError_;

    HandControl              hand_;
    std::uint16_t            handSeq_{};
    std::string              handWhat_;
    std::string              handAnswer_;
    bool                     handAnswerBad_{};
    unsigned                 kept_{};
    std::optional<TimePoint> releasedAt_;

    unsigned                             stuckDiagnostics_{};
    std::optional<Protocol::MilliAmps16> backupFail_;
};

}   // namespace Tui
