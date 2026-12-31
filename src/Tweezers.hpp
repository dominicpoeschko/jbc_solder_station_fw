#pragma once
// Tweezers in J9 (selection 4, remote/Outputs.hpp): two cartridges on one connector, each regulated on its own: the order of
// reading and heating, the two controllers and guards. Temp drives the switches by it; tests/tweezers_test.cpp runs it on
// simulated tips. No real tweezers have been heated by it yet.
//
// The tool is a JBC AM120-A with two C120 (measured 2026-12-29, plans/jbc_tweezers_48v): arm A's heater on J9.2, arm B's on
// J9.4, both to COM (J9.3), both shells on J9.1. A C120's thermocouple sits between its shell and its COM end, so with
// both COM wires joined the two thermocouples are in parallel and each reading is a mix of both arms. JBC's station has a
// diode in each COM wire, in opposite directions; the plug's adapter needs the same (tweezers_wiring.py there):
//   arm A: anode at the handle's pin 2, cathode at J9.3    arm B: anode at J9.3, cathode at the handle's pin 3
// They part the thermocouples (millivolts do not pass a silicon diode) and give each arm one half-wave. In the other one its
// current would return through both thermocouples and the other arm's diode: an arm is heated in its own only.
//
// The frame, `length` half-cycles, the same at every duty (the one-tip frame: HeatFrame.hpp):
//
//   crossing into slot 0   arm A's reading; then arm B's thermocouple on the amplifier, arm A's switch stays closed
//   crossing into slot 1   arm B's reading; at its peak the holder's pulse
//   slots 1 .. 5           heat: arm A in the half-cycles of its polarity, arm B in the others, as each one's PID asked
//   slots 6 .. 10          idle; arm A's switch and thermocouple selected again. Five, not three: after arm A's heat the lower
//                          half-wave's reading is on the amplifier's floor for five crossings and right at the seventh (measured
//                          2026-12-29, runs/arms_frames_200_300.txt there) - the mean fell by 60 °C at full power, and Er10 tripped
//
// Nothing heats before the readings have said that it is tweezers (J9Tool.hpp), after every pull again.
//
// Only the heated arm's tip switch is closed: it goes on together with the common one (both are two MOSFETs behind a VOM1271,
// closed after the same time) and back to arm A's with its switch-off.
#include "Cartridge.hpp"
#include "J9Tool.hpp"
#include "PulseResponse.hpp"
#include "SecondTool.hpp"
#include "TipGuard.hpp"
#include "TipReading.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <optional>
#include <utility>

namespace Tweezers {

enum class Arm : std::uint8_t { a, b };

constexpr std::size_t index(Arm arm) { return arm == Arm::a ? 0 : 1; }

/// The arm whose half-wave this is, `positive` as ZCD::edge. Measured 2026-12-29 with the diodes in the tweezers' stand, one tip
/// at a time: arm A (J9 pin 2) draws +13 A and arm B (pin 4) -13.7 A, each in one half-wave only, 0 A in the other; the
/// negative current flows in the half-wave ZCD::edge calls negative.
constexpr bool armBPositive = false;

/// What a C120's tip has against what the C245's calibration makes of its thermocouple. Measured 2026-12-29 with solder on a type K
/// sensor (Hakko 191-212; plans/jbc_tweezers_48v): read 107 / 158 / 184 = 212 / 317 / 370 °C. Two runs before, one on each arm, gave up
/// to 20 °C less (190 = 360 °C): a contact can only lose heat, so the highest counts. Cold 15 = 23 °C. Before this the tips were held at
/// ~600 °C for a setpoint of 300 and glowed.
///
/// Everything inside Pair - readings, setpoint, gains, shifts, c120Rules - is as read, as it was tuned and recorded. Temp converts at
/// its edge: the setpoint on the way in, every temperature on the way out.
struct Scale {
    using Centi = TipReading::Centi;

    static constexpr std::int32_t gainPercent = 202;
    static constexpr Centi        below       = TipReading::degrees(4);

    static constexpr Centi real(Centi read) { return read * gainPercent / 100 - below; }

    static constexpr Centi read(Centi real) { return (real + below) * 100 / gainPercent; }
};

constexpr Arm armOf(bool positive) { return positive == armBPositive ? Arm::b : Arm::a; }

struct Frame {
    static constexpr std::uint32_t length    = 11;
    static constexpr std::uint32_t firstHeat = 1;
    static constexpr std::uint32_t lastHeat  = 5;
    static_assert(length % 2 == 1);
    /// One half-cycle of heat, and an arm's PID output at full power (per mille of its share).
    static constexpr std::int32_t whole = 1000;
    /// What an output of `whole` asks for in two frames, in half-cycles; the slots give an arm heatSlots in them (2 and 3 in
    /// turn): the most a PID may ask for is below that, or the rest stays owed and heats after the PID has let go.
    static constexpr std::int32_t shareTwice = 7;
    static constexpr std::int32_t heatSlots  = static_cast<std::int32_t>(lastHeat - firstHeat + 1);
    static_assert(Cartridge::profile(Cartridge::Type::c120).outMax * shareTwice
                  <= whole * heatSlots);

    std::uint32_t slot{length - 1};
    bool looking{false};   // no heat, no pulse: a look at the other connectors (SecondTool.hpp)
    std::array<std::int32_t, 2> owed{whole / 2, whole / 2};

    constexpr void crossing() { slot = slot + 1 == length ? 0 : slot + 1; }

    /// The arm this crossing's conversion belongs to; nullopt: nobody's (heat or the pulse before it).
    [[nodiscard]] constexpr std::optional<Arm> reading() const {
        if(slot == 0) { return Arm::a; }
        if(slot == 1) { return Arm::b; }
        return std::nullopt;
    }

    [[nodiscard]] constexpr bool senseHolder() const { return slot == 1 && !looking; }

    /// Arm `arm`'s output for the frame that begins; what one could not deliver is owed on, up to a frame's worth.
    constexpr void begin(Arm          arm,
                         std::int32_t out) {
        auto& o = owed[index(arm)];
        o       = out <= 0 ? std::min(o, whole - 1)
                           : std::min(o + (std::min(out, whole) * shareTwice / 2),
                                      (whole * (shareTwice / 2 + 1)) + whole - 1);
    }

    /// The arm to heat in this half-cycle; the caller reports heated().
    [[nodiscard]] constexpr std::optional<Arm> due(bool positive) const {
        auto const arm = armOf(positive);
        if(looking || slot < firstHeat || slot > lastHeat || owed[index(arm)] < whole) {
            return std::nullopt;
        }
        return arm;
    }

    /// The sensor's test (PulseResponse.hpp): none, or every slot of the frame.
    constexpr void only(Arm  arm,
                        bool full) {
        owed[index(arm)] = full ? (whole * heatSlots) : 0;
    }

    constexpr void heated(Arm arm) { owed[index(arm)] -= whole; }

    constexpr void reset() { owed = {whole / 2, whole / 2}; }
};

/// What the amplifier is on.
enum class Input : std::uint8_t { armA, armB, channel1, channel2 };

/// Both arms: a reading, a PID and a tip guard each; the current sensor and the frame are shared. A fault of one stops both.
template<typename Pid, typename TimePoint>
struct Pair {
    using Guard = TipGuard<TimePoint>;
    using Centi = TipReading::Centi;

    // Er4 at the same real temperature as every other cartridge's
    static_assert(TipReading::distance(Scale::real(Centi{safetyConfig::c120Rules.overRange}),
                                       Centi{safetyConfig::overRange})
                    < TipReading::degrees(3)
                  && TipReading::distance(Scale::real(Centi{
                                            safetyConfig::c120Rules.overRangeResume}),
                                          Centi{safetyConfig::overRangeResume})
                       < TipReading::degrees(3));

    static constexpr std::uint8_t channel = 3;
    static constexpr auto         type    = Cartridge::Type::c120;

    struct Side {
        Pid&         pid;
        Guard&       guard;
        Centi        last{};      // the half-wave's shift taken off
        Centi        reading{};   // the mean of the last two: both polarities
        TimePoint    at{};
        std::int32_t out{};
        bool         have{false};

        PulseResponse sensor{};
        std::int32_t  heated{};   // half-cycles since its last reading
    };

    Frame      frame{};
    SecondTool others{};

    /// `pidA`, `guardA`: arm A's are the one-tip loop's, which rests meanwhile (RAM); who drops the Pair gives them their
    /// gains and rules back. `gains`: the tunables', for one tip.
    Pair(Pid&                       pidA,
         Guard&                     guardA,
         typename Pid::Gains const& gains)
      : pidB_{
          gains
    }
      , arms{Side{.pid   = pidA,
                  .guard = guardA},
             Side{.pid   = pidB_,
                  .guard = guardB_}} {
        for(auto& s : arms) {
            s.guard.cartridge(type);
            s.guard.overRange(false);   // until they are known to be C120
        }
        setGains(gains);
    }

    Pair(Pair const&)            = delete;
    Pair& operator=(Pair const&) = delete;
    Pair(Pair&&)                 = delete;
    Pair& operator=(Pair&&)      = delete;
    ~Pair()                      = default;

private:
    Pid   pidB_;
    Guard guardB_{};

public:
    std::array<Side, 2> arms;

    [[nodiscard]] Side& side(Arm arm) { return arms[index(arm)]; }

    [[nodiscard]] Side const& side(Arm arm) const { return arms[index(arm)]; }

    /// One frame as it was, for the trace line (main.cpp logArmsFrame): every slot's conversion (0: arm A, 1: arm B, the others
    /// arm A's input while it settles), the slots each arm was heated in (bit = slot) and slot 0's half-wave.
    struct Trace {
        std::array<std::uint16_t, Frame::length> raw{};
        std::uint16_t                            heatedA{};
        std::uint16_t                            heatedB{};
        bool                                     positive{};
        std::uint8_t                             number{};
    };

    [[nodiscard]] Trace const& lastFrame() const { return lastFrame_; }

    /// Half-cycles an arm was heated in the other one's half-wave (each ended at its peak): 0, or 1 after a wrong armBPositive.
    std::uint32_t wrongHalfWaves{};
    /// A heated peak this large has a sign.
    static constexpr auto signSeen = 1000 * Guard::milliAmps;

    /// The stand's diodes shift an arm's reading, up in the positive half-wave and down in the other, by the same cold, at 200
    /// and at 300 °C (measured 2026-12-29, runs/arms_frames_200_300.txt). The mean of two is right without these numbers but
    /// for a tip below ~95 °C: there the lower one is on the amplifier's floor and counts as the upper one before it.
    static constexpr std::array<Centi, 2> shift{TipReading::degrees(62), TipReading::degrees(67)};
    static constexpr Centi                floorBelow = TipReading::degrees(45);

    static constexpr Arm opposite(Arm arm) { return arm == Arm::a ? Arm::b : Arm::a; }

    /// The latched fault if one arm has one, else arm A's, else arm B's.
    [[nodiscard]] TipFault fault() const {
        auto const a = arms[0].guard.fault();
        auto const b = arms[1].guard.fault();
        return a == TipFault::none || latches(b) ? b == TipFault::none ? a : b : a;
    }

    [[nodiscard]] bool latched() const { return latches(fault()); }

    /// What is plugged in. Only tweezers are heated here; one tip is the one-tip loop's (selection 3).
    [[nodiscard]] J9Tool::Kind kind() const { return tool_.kind(); }

    /// A handle without a tip: arm A's input rests at its upper end (Er4), arm B's reads steady (measured 2026-12-29). Nothing
    /// that could be heated: as good as nothing plugged in. Never of tweezers that were known: there it is a fault.
    [[nodiscard]] bool emptyHandle() const {
        return tool_.kind() == J9Tool::Kind::unknown
            && arms[0].guard.fault() == TipFault::overRange;
    }

    /// Every crossing's conversion. The arm to heat in this half-cycle: its tip switch and the common one.
    std::optional<Arm> crossing(TimePoint                      now,
                                std::uint16_t                  raw,
                                TipReading::Calibration const& calibration,
                                Centi                          setpoint,
                                bool                           positive,
                                bool                           allowed,
                                bool                           removed) {
        frame.crossing();
        if(frame.slot == 0) {
            auto const n = static_cast<std::uint8_t>(thisFrame_.number + 1U);
            lastFrame_   = thisFrame_;
            thisFrame_   = Trace{};

            thisFrame_.number   = n;
            thisFrame_.positive = positive;
        }
        thisFrame_.raw[frame.slot] = raw;
        auto const sample          = TipReading::temperature(raw, calibration);
        // in a scan no reading is an arm's; a peak that never came left the amplifier where it was: none then either
        auto const arm = others.scanning() ? std::nullopt : frame.reading();
        if(removed || pulled()) { forgetTool(); }
        bool const may = allowed && tool_.kind() == J9Tool::Kind::tweezers;
        if(arm && amplifier_ == (*arm == Arm::a ? Input::armA : Input::armB)) {
            take(*arm, now, raw, sample, positive != inverted_, setpoint, may, removed);
            recovered();
            identify(*arm, positive, sample);
        } else if(frame.looking) {
            look(now, raw, sample);
        }
        if(frame.slot == 0) { beginLook(may); }
        if(removed) { others.doubt(); }
        if(!may || fault() != TipFault::none) {
            for(auto& s : arms) { s.pid.reset(); }
        }
        auto const heat = frame.due(positive != inverted_);
        if(!heat || !may || !mayHeat(*heat, now)) { return std::nullopt; }
        frame.heated(*heat);
        ++side(*heat).heated;
        auto& slots = *heat == Arm::a ? thisFrame_.heatedA : thisFrame_.heatedB;
        slots       = static_cast<std::uint16_t>(slots | (1U << frame.slot));
        return heat;
    }

    /// Every peak's current conversion, `heating`: the arm crossing() gave. True: the heater off now.
    bool current(TimePoint          now,
                 std::uint16_t      raw,
                 std::optional<Arm> heating,
                 bool               positive) {
        bool off = false;
        for(auto const arm : {Arm::a, Arm::b}) {
            // the other arm's heat says nothing about this one
            if(heating && *heating != arm) { continue; }
            off = side(arm).guard.currentSample(now, raw, heating.has_value(), positive) || off;
        }
        // the current's sign is the winding's: arm A's diode lets the positive one through (measured 2026-12-29). The other sign
        // is the other half-wave, its current runs through the thermocouples' wires: off, and the other way round from here
        if(heating) {
            auto const& g        = side(*heating).guard;
            bool const  flowsOut = static_cast<std::int32_t>(raw) >= g.currentZero();
            if(g.lastHeatedCurrent() >= signSeen && flowsOut != (*heating == Arm::a)) {
                inverted_ = !inverted_;
                ++wrongHalfWaves;
                off = true;
            }
        }
        if(off) { stop(); }
        return off;
    }

    /// After it: whose thermocouple goes on the amplifier now, for the next crossing's conversion.
    Input changeover() {
        if(frame.looking && (others.scanning() || frame.slot >= 1)) {
            static_cast<void>(others.next(channel, frame.slot - 1));   // a scan asks no slot
        }
        auto const at = frame.looking ? others.amplifier() : channel;
        amplifier_    = at == 1         ? Input::channel1
                      : at == 2         ? Input::channel2
                      : frame.slot == 0 ? Input::armB
                                        : Input::armA;
        return amplifier_;
    }

    /// Whose tip switch is closed while nothing heats: the one being read. Through the other one's a tip alone in the tweezers reads
    /// as open (measured 2026-12-29).
    [[nodiscard]] Arm resting() const { return amplifier_ == Input::armB ? Arm::b : Arm::a; }

    /// Both arms empty and a scan (SecondTool.hpp) on another connector: its tip switch is closed instead.
    [[nodiscard]] std::optional<std::uint8_t> scanned() const {
        if(!others.scanning() || (amplifier_ != Input::channel1 && amplifier_ != Input::channel2)) {
            return std::nullopt;
        }
        return amplifier_ == Input::channel1 ? std::uint8_t{1} : std::uint8_t{2};
    }

    /// Somebody else drove the switches (ForceOutputs): the amplifier is back on arm A, both loops start again.
    void restart() {
        frame.looking = false;
        others.breakOff();
        forgetTool();
        sampleA_.reset();
        amplifier_ = Input::armA;
        for(auto& s : arms) {
            s.have = false;
            s.out  = 0;
            s.pid.reset();
        }
        others.doubt();
        stop();
    }

    /// The tunables' gains, for one tip.
    void setGains(typename Pid::Gains const& gains) {
        for(auto& s : arms) {
            s.pid.setGains(Cartridge::gainsFor(gains, type));
            s.pid.reset();
        }
    }

private:
    void take(Arm           arm,
              TimePoint     now,
              std::uint16_t raw,
              Centi         sample,
              bool          upper,
              Centi         setpoint,
              bool          allowed,
              bool          removed) {
        auto&      s     = side(arm);
        auto const by    = shift[index(arm)];
        bool const floor = !upper && sample < floorBelow && s.have && s.last < floorBelow + by;
        auto const level = floor ? s.last : upper ? sample - by : sample + by;
        s.reading        = TipReading::mean(level, s.have ? s.last : level);
        s.last           = level;
        s.have           = true;
        bool const off   = s.guard.conversion(now, raw, sample, s.reading, setpoint, removed);
        bool const free  = allowed && !removed && clear(s.guard) && clear(side(opposite(arm)).guard)
                        && !side(opposite(arm)).sensor.testing();
        bool const was   = s.sensor.testing();
        // the lower half-wave's sample on the amplifier's floor: the calibration's offset makes it ~95 °C with the shift, no reading
        bool const cutOff = !upper && sample < floorBelow;
        auto const answer = s.sensor.reading(thisFrame_.number,
                                             cutOff  ? Centi{}
                                             : upper ? sample - by
                                                     : sample + by,
                                             std::exchange(s.heated, 0),
                                             free);
        if(side(opposite(arm)).sensor.testing()) {
            s.out
              = 0;   // both rest: the other one's heat disturbs the reading, and in a joint its temperature
            frame.only(arm, false);
        } else if(s.sensor.testing()) {
            frame.only(arm, s.sensor.heat() == PulseResponse::Heat::full);   // the PID rests
        } else {
            if(was) { frame.only(arm, false); }
            s.out
              = s.pid.update(TipReading::count(setpoint), TipReading::count(s.reading), now - s.at);
            frame.begin(arm, s.out);
        }
        s.at = now;
        if(answer == PulseResponse::Answer::alive) { s.guard.sensorAlive(); }
        if(answer == PulseResponse::Answer::weak && s.guard.weakSensor()) { stop(); }
        // Er1 counts time at full power: none while the other arm keeps this one cold
        bool const full = allowed && !testing() && s.out > Cartridge::fullPowerAbove(type)
                       && clear(side(opposite(arm)).guard);
        if(s.guard.powerUpdate(now, s.reading, full) || off) { stop(); }
    }

    /// An input that was tweezers' or one tip's and is open now. One tip leaves arm B's pin open: no pull.
    [[nodiscard]] bool pulled() const {
        using Heated = SecondTool::Heated;
        return SecondTool::heatedOf(arms[0].guard) == Heated::open
            || (tool_.kind() == J9Tool::Kind::tweezers
                && SecondTool::heatedOf(arms[1].guard) == Heated::open);
    }

    /// What is in J9 is open again. It may be a hot C245, whose readings are its temperature: Er4 as for every other one until then.
    void forgetTool() {
        tool_.forget();
        for(auto& side : arms) {
            side.guard.overRange(false);
            side.sensor.forget();
        }
    }

    /// Both arms' readings of one frame, no crossing between them lost.
    void identify(Arm   arm,
                  bool  positive,
                  Centi sample) {
        if(arm == Arm::a) {
            sampleA_ = sample;
            return;
        }
        if(!sampleA_ || tool_.kind() != J9Tool::Kind::unknown) { return; }
        tool_.frame(!positive, *sampleA_, sample);
        sampleA_.reset();
        if(tool_.kind() == J9Tool::Kind::tweezers) {
            inverted_ = tool_.inverted();
            for(auto& side : arms) { side.guard.overRange(true); }
            others.doubt();
            stop();   // no heat in this frame: the next one looks for a second tool first
        }
    }

    /// One of the arms' sensors is being asked (PulseResponse.hpp).
    [[nodiscard]] bool testing() const {
        return arms[0].sensor.testing() || arms[1].sensor.testing();
    }

    static bool clear(Guard const& g) { return g.fault() == TipFault::none && !g.testing(); }

    /// An arm waits while the other one has a fault, and in the other one's sensor test: both hold the same joint, heat from
    /// this side would keep the tested reading from falling. Never both for each other: while one has Er7 the other one is
    /// not heated and cannot get it, and every other held fault clears by its readings.
    bool mayHeat(Arm       arm,
                 TimePoint now) {
        return clear(side(opposite(arm)).guard) && side(arm).guard.mayHeat(now);
    }

    /// Open: both arms are, or the handle has no tip. One of them steady again: a cartridge is back.
    [[nodiscard]] SecondTool::Heated heated() const {
        using Heated = SecondTool::Heated;
        if(emptyHandle()) { return arms[0].guard.steadyAgain() ? Heated::back : Heated::open; }
        auto const a = SecondTool::heatedOf(arms[0].guard);
        auto const b = SecondTool::heatedOf(arms[1].guard);
        if(a == Heated::ready || b == Heated::ready) { return Heated::ready; }
        return a == Heated::back || b == Heated::back ? Heated::back : Heated::open;
    }

    void beginLook(bool allowed) {
        bool const wants = allowed && (arms[0].out > 0 || arms[1].out > 0);
        frame.looking
          = !latched()
         && others.begin(channel, wants, arms[0].guard.fault() == TipFault::secondTool, heated());
    }

    void look(TimePoint     now,
              std::uint16_t raw,
              Centi         sample) {
        auto const slot = frame.slot - 1;   // SecondTool's
        if(!others.take(channel, slot, raw, sample)) { return; }
        bool off = false;
        for(auto& s : arms) { off = s.guard.others(now, others.seen()) || off; }
        if(off) { stop(); }
    }

    /// A held fault went: anything may have been plugged in meanwhile, no heat before the next look.
    void recovered() {
        bool const holds = fault() != TipFault::none;
        if(held_ && !holds) {
            others.doubt();
            stop();
        }
        held_ = holds;
    }

    /// `looking` stays: the look ends by itself with the amplifier back on arm A.
    void stop() { frame.reset(); }

    J9Tool               tool_{};
    std::optional<Centi> sampleA_{};   // this frame's
    Trace                thisFrame_{};
    Trace                lastFrame_{};
    bool                 held_{false};
    bool  inverted_{false};   // the mains half-waves the other way round than armBPositive says
    Input amplifier_{Input::armA};
};

}   // namespace Tweezers
