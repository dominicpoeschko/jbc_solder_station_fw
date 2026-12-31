#pragma once
// Which cartridge is plugged in, told by its heater current, and what follows from it: 24 or 48 V, the gains, the power
// limit, the tip guard's rules (TimingConfig.hpp HeatRules). Shared by Temp (src/Temperature.hpp) and the host tests.
//
// Measured on the station (2026-12-29, five cartridges, peak current cold at 24 V): C470 5.1 and 5.9 A, C245 10.3, 11.5 and
// 12.1 A. Every cartridge starts as unknown at 24 V; the first idHalfCycles heated half-cycles name it. A C245 on 48 V
// would take four times its power, so 48 V comes only for a named C470 and goes with everything that casts a doubt on it:
// a pulled tip, any tip guard fault, forced outputs, a current no C470 draws.
#include <algorithm>
#include <cstdint>
#include <mp-units/systems/si.h>

namespace Cartridge {

using MilliAmps = mp_units::quantity<mp_units::si::milli<mp_units::si::ampere>, std::int32_t>;

constexpr MilliAmps milliAmps(std::int32_t v) {
    return MilliAmps{v, mp_units::si::milli<mp_units::si::ampere>};
}

/// c120: one arm of tweezers (Tweezers.hpp). The Selector never names it: cold it draws more than a C245.
enum class Type : std::uint8_t { unknown, c245, c470, c120 };

constexpr char const* name(Type t) {
    switch(t) {
    case Type::unknown: return "unknown";
    case Type::c245:    return "C245";
    case Type::c470:    return "C470";
    case Type::c120:    return "C120";
    }
    return "?";
}

struct Profile {
    bool supply48;   ///< the windings in series (PA11 select_24_48)
    /// The gains, as multiples of the tunables' (a tunable at 0 is 0 for every cartridge).
    std::int32_t kpTimes;
    std::int32_t kiTimes;
    std::int32_t kdTimes;
    std::int32_t outMax;   ///< the most the PID may ask for, per mille of all half-cycles
};

inline constexpr Profile c245Profile{.supply48 = false,
                                     .kpTimes  = 1,
                                     .kiTimes  = 1,
                                     .kdTimes  = 1,
                                     .outMax   = 1000};
/// ~380 W with every half-cycle at 48 V (11 A peak): held to ~250 W, the rating a forum post gives the T470 (not a JBC
/// document). The tip is ~8 times as heavy as a C245's: 6 °C per 1.1 s at 24 V (2026-12-29). Gains: from a sweep
/// on the model in tests/heater_control_test.cpp, no 48 V heat-up recorded yet. Higher ones turn the reading's noise into
/// heat: holding a temperature takes ~3 % of the power, and the output cannot go below 0.
inline constexpr Profile c470Profile{.supply48 = true,
                                     .kpTimes  = 2,
                                     .kiTimes  = 2,
                                     .kdTimes  = 2,
                                     .outMax   = 650};

/// One C120 (1.976 ohm cold, measured 2026-12-29), at 24 V in its share of the tweezers' frame (Tweezers.hpp: an output
/// of 1000 is 3.5 of 11 half-cycles, ~50 W): held to the 2.5 the frame can give, about the 40 W it is rated. The gains are
/// from a sweep on the tip fitted to a recorded run (2026-12-29, tests/tweezers_test.cpp): its thermocouple is next to the
/// heater, the D part a C245 needs for a reading that lags only slows it (200 to 300 °C: 3.4 s with a C245's gains, 1.6 s).
inline constexpr Profile c120Profile{.supply48 = false,
                                     .kpTimes  = 1,
                                     .kiTimes  = 4,
                                     .kdTimes  = 0,
                                     .outMax   = 710};

constexpr Profile const& profile(Type t) {
    return t == Type::c470 ? c470Profile : t == Type::c120 ? c120Profile : c245Profile;
}

/// Unknown and C245 are treated alike: naming a C245 changes nothing in the running loop.
constexpr bool sameProfile(Type a,
                           Type b) {
    return &profile(a) == &profile(b);
}

/// The tunables' gains for a cartridge.
template<typename Gains>
constexpr Gains gainsFor(Gains g,
                         Type  t) {
    auto const& p = profile(t);
    g.kp *= p.kpTimes;
    g.ki *= p.kiTimes;
    g.kd *= p.kdTimes;
    g.outMax = std::min(g.outMax, p.outMax);
    return g;
}

/// Er1's "full power": 92 % of what the cartridge may get.
constexpr std::int32_t fullPowerAbove(Type t) { return profile(t).outMax * 92 / 100; }

struct Selector {
    static constexpr std::uint32_t idHalfCycles = 3;
    /// The limits lie >= 2 A from every measured cartridge: 10 % of mains voltage move none of them across.
    static constexpr MilliAmps c470Min = milliAmps(4'000);
    static constexpr MilliAmps c245Min = milliAmps(8'000);
    /// At 48 V a C470 draws ~11 A (11.8 the stronger one). The ADC clips at +13.1 A in one mains polarity, -24 in the other.
    static constexpr MilliAmps overCurrent48 = milliAmps(13'000);
    /// Half-cycles without heat after the changeover. The VOM1271 drivers open in ~65 us and close in under 2 ms.
    static constexpr std::uint32_t settleHalfCycles = 2;

    Type          type{Type::unknown};
    MilliAmps     namedBy{};        // the peak that named it
    std::uint32_t overCurrents{};   // 48 V taken back for overCurrent48, since the boot

    [[nodiscard]] constexpr bool on48() const { return on48_; }

    /// At every zero crossing, before anything switches the heater on. True: the winding switch goes to on48() now.
    constexpr bool crossing(bool heaterOn) {
        if(settle_ != 0) { --settle_; }
        if(heaterOn || on48_ == profile(type).supply48) { return false; }
        on48_   = !on48_;
        settle_ = settleHalfCycles;
        return true;
    }

    /// Not between the decision for a voltage and the settled switches.
    [[nodiscard]] constexpr bool mayHeat() const {
        return settle_ == 0 && on48_ == profile(type).supply48;
    }

    /// The current at a heated half-cycle's peak. True: the type changed.
    constexpr bool peak(MilliAmps amps) {
        if(on48_) {
            if(amps < overCurrent48) { return false; }
            ++overCurrents;
            refused48_ = true;   // no second try before it was pulled
            type       = Type::unknown;
            run_       = 0;
            return true;
        }
        Type const seen = amps >= c245Min                ? Type::c245
                        : amps >= c470Min && !refused48_ ? Type::c470
                                                         : Type::unknown;
        run_            = seen == candidate_ ? run_ + 1 : 1;
        candidate_      = seen;
        if(run_ < idHalfCycles || seen == type) { return false; }
        type    = seen;
        namedBy = amps;
        return true;
    }

    /// Pulled, a tip guard fault or forced outputs: unknown again. True: the type changed.
    constexpr bool drop() {
        run_       = 0;
        refused48_ = false;
        if(type == Type::unknown) { return false; }
        type = Type::unknown;
        return true;
    }

private:
    bool          on48_{false};
    bool          refused48_{false};
    std::uint32_t settle_{};
    std::uint32_t run_{};
    Type          candidate_{Type::unknown};
};

}   // namespace Cartridge
