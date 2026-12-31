#pragma once
// What a host may change on the station (Protocol::SetTunable), with names, units, ranges and
// defaults - one table both sides read, as water_mix's Regulator::Info. A change is used at once and
// lives in RAM; Protocol::StoreTunables writes them all to the EEPROM emulation, which is what the
// station starts with (the solder temperature is stored on every change, as a knob press).
//
// Every value is typed (remote/Units.hpp): a temperature, a gain or a duration, each in the unit a
// screen shows with `decimals` (kp's Kp counts thousandths of 1/°C: 300 is "0.300 1/°C"). A host's
// editor works on that count (raw(), View) - the edge where a typed number meets a typed text.
//
// Not in here on purpose: the heater itself, and the 1 h safety latch (TimingConfig.hpp
// failTimeOut and maxRuntime, CLAUDE.md "The safety latch") - no command reaches those.
#include "Outputs.hpp"
#include "Units.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <utility>
#include <variant>

namespace Remote {

/// Position in Values, in SetTunable's variant and in `infos`.
enum Index : std::uint8_t {
    solder,   ///< what Solder regulates to; stored in the EEPROM, as a knob press
    sleep,    ///< what Sleep regulates to after its delay
    kp,       ///< PID gains (ApplicationConfig.hpp heaterGains)
    ki,
    kd,
    tau,          ///< the PID's derivative filter
    standby,      ///< Sleep/Solder -> Standby (heater off) without a handling event
    sleepDelay,   ///< Sleep's delay before the sleep temperature is set
    channel,      ///< the connector that heats (remote/Outputs.hpp)
    sound,        ///< the buzzer's loudness; a long press of the knob switches it off and on
    count
};

struct Values {
    Protocol::DegC      solder;
    Protocol::DegC      sleep;
    Protocol::Kp        kp;
    Protocol::Ki        ki;
    Protocol::Kd        kd;
    Protocol::Millis16  tau;
    Protocol::Seconds16 standby;
    Protocol::Seconds16 sleepDelay;
    Protocol::Channel   channel;
    Protocol::Loudness  sound;

    constexpr bool operator==(Values const&) const = default;
};

/// Values' members in Index order.
inline constexpr std::tuple members{&Values::solder,
                                    &Values::sleep,
                                    &Values::kp,
                                    &Values::ki,
                                    &Values::kd,
                                    &Values::tau,
                                    &Values::standby,
                                    &Values::sleepDelay,
                                    &Values::channel,
                                    &Values::sound};
static_assert(std::tuple_size_v<decltype(members)> == count);

template<std::size_t I>
constexpr auto& at(Values& v) {
    return v.*std::get<I>(members);
}

template<std::size_t I>
constexpr auto const& at(Values const& v) {
    return v.*std::get<I>(members);
}

template<std::size_t I>
using TypeAt = std::remove_cvref_t<decltype(at<I>(std::declval<Values&>()))>;

/// One tunable's value, the alternative's index its Index (SetTunable).
using Tunable = decltype([]<std::size_t... Is>(std::index_sequence<Is...>) {
    return std::variant<TypeAt<Is>...>{};
}(std::make_index_sequence<count>{}));

/// Tunable `I` with `value`.
template<std::size_t I>
constexpr Tunable tunable(TypeAt<I> value) {
    return Tunable{std::in_place_index<I>, value};
}

/// `f(std::integral_constant<std::size_t, I>{})` for every tunable.
template<typename F>
constexpr void forEach(F&& f) {
    [&]<std::size_t... Is>(std::index_sequence<Is...>) {
        (f(std::integral_constant<std::size_t, Is>{}), ...);
    }(std::make_index_sequence<count>{});
}

/// `f(std::integral_constant<std::size_t, I>{})` for the tunable at runtime index `i` (< count); its result.
template<typename F>
constexpr auto visitAt(std::size_t i,
                       F&&         f) {
    using R = decltype(f(std::integral_constant<std::size_t, 0>{}));
    if constexpr(std::is_void_v<R>) {
        forEach([&](auto idx) {
            if(idx == i) { f(idx); }
        });
    } else {
        R r{};
        forEach([&](auto idx) {
            if(idx == i) { r = f(idx); }
        });
        return r;
    }
}

/// A value's number in its own unit - Kp 300 is 0.300 1/°C, with its Info's 3 decimals.
template<typename Q>
constexpr std::int32_t raw(Q q) {
    if constexpr(requires { q.count(); }) {
        return static_cast<std::int32_t>(q.count());
    } else {
        return static_cast<std::int32_t>(q.numerical_value_in(Q::unit));
    }
}

/// raw()'s inverse; `r` must fit Q's rep (clamp it into its Info's range first).
template<typename Q>
constexpr Q fromRaw(std::int32_t r) {
    using Rep = typename Q::rep;
    if constexpr(requires(Q q) { q.count(); }) {
        return Q{static_cast<Rep>(r)};
    } else {
        return Q{static_cast<Rep>(r), Q::reference};
    }
}

/// One tunable.
template<typename Q>
struct Info {
    std::string_view name;
    std::string_view unit;   ///< as shown: raw() with `decimals` is a number in it
    std::uint8_t     decimals;
    Q                min;
    Q                max;
    Q                fallback;   ///< the default
    Q                step;       ///< what one arrow press changes it by in the remote
    std::string_view help;
};

/// The knob reaches 512 °C (ApplicationConfig.hpp RotaryEncoder); a remote stops below that.
inline constexpr Protocol::DegC maxRemote = Protocol::degC(450);

namespace Detail {
    using namespace std::chrono_literals;
    using Protocol::degC;

    constexpr Protocol::Kp kp(std::uint16_t m) {
        return Protocol::Kp{m, Protocol::milliOf<Protocol::perDegC>};
    }

    constexpr Protocol::Ki ki(std::uint16_t m) {
        return Protocol::Ki{m, Protocol::milliOf<Protocol::perDegCSecond>};
    }

    constexpr Protocol::Kd kd(std::uint16_t m) {
        return Protocol::Kd{m, Protocol::milliOf<Protocol::secondPerDegC>};
    }

    constexpr Protocol::Millis16 ms(std::uint16_t v) { return Protocol::Millis16{v}; }

    constexpr Protocol::Seconds16 s(std::uint16_t v) { return Protocol::Seconds16{v}; }

    constexpr Protocol::Channel channelOf(std::uint16_t c) {
        return Protocol::Channel{c, mp_units::one};
    }

    // parentheses, not braces: the formatter aligns a braced list of structs as one table, and these differ in type
    inline constexpr std::tuple infos(
      Info<Protocol::DegC>{.name     = "solder temp",
                           .unit     = "°C",
                           .decimals = 0,
                           .min      = degC(100),
                           .max      = maxRemote,
                           .fallback = degC(320),
                           .step     = degC(5),
                           .help     = "Solder setpoint; stored like a knob press"},
      Info<Protocol::DegC>{.name     = "sleep temp",
                           .unit     = "°C",
                           .decimals = 0,
                           .min      = degC(0),
                           .max      = degC(300),
                           .fallback = degC(210),
                           .step     = degC(5),
                           .help     = "Setpoint with the iron in its holder"},
      Info<Protocol::Kp>{.name     = "kp",
                         .unit     = "1/°C",
                         .decimals = 3,
                         .min      = kp(0),
                         .max      = kp(5000),
                         .fallback = kp(300),
                         .step     = kp(10),
                         .help     = "Proportional gain: tenths of full power per °C of error"},
      Info<Protocol::Ki>{.name     = "ki",
                         .unit     = "1/°C s",
                         .decimals = 3,
                         .min      = ki(0),
                         .max      = ki(5000),
                         .fallback = ki(50),
                         .step     = ki(10),
                         .help     = "Integral gain (0: a PD loop)"},
      Info<Protocol::Kd>{.name     = "kd",
                         .unit     = "s/°C",
                         .decimals = 3,
                         .min      = kd(0),
                         .max      = kd(5000),
                         .fallback = kd(100),
                         .step     = kd(10),
                         .help     = "Derivative gain, on the measurement"},
      // tau from half the PID's period up - it runs every half-cycle (10 ms at 50 Hz) since 2026-11-07: below, the
      // derivative filter's pole is negative and D rings (Kvasir::Control::Pid, "keep tau >= dt / 2")
      Info<Protocol::Millis16>{.name     = "tau",
                               .unit     = "ms",
                               .decimals = 0,
                               .min      = ms(5),
                               .max      = ms(5000),
                               .fallback = ms(400),
                               .step     = ms(10),
                               .help     = "Derivative filter time constant"},
      Info<Protocol::Seconds16>{.name     = "standby after",
                                .unit     = "s",
                                .decimals = 0,
                                .min      = s(30),
                                .max      = s(1800),
                                .fallback = s(300),
                                .step     = s(30),
                                .help     = "Heater off after this long without handling"},
      Info<Protocol::Seconds16>{.name     = "sleep delay",
                                .unit     = "s",
                                .decimals = 0,
                                .min      = s(0),
                                .max      = s(600),
                                .fallback = s(0),
                                .step     = s(5),
                                .help     = "Time in the holder before the sleep temp applies"},
      Info<Protocol::Channel>{
        .name     = "channel",
        .unit     = "",
        .decimals = 0,
        .min      = channelOf(1),
        .max      = channelOf(Protocol::selections),
        .fallback = channelOf(1),
        .step     = channelOf(1),
        .help     = "The connector that heats; follows the tool by itself (4: tweezers in J9)"},
      Info<Protocol::Loudness>{.name     = "sound",
                               .unit     = "",
                               .decimals = 0,
                               .min      = Protocol::silent,
                               .max      = Protocol::loudest,
                               .fallback = Protocol::loudest,
                               .step     = channelOf(1),
                               .help     = "Buzzer: 0 off, 1 soft, 2 loud (a long press: off/on)"});
}   // namespace Detail

template<std::size_t I>
constexpr Info<TypeAt<I>> const& info() {
    return std::get<I>(Detail::infos);
}

template<std::size_t I>
constexpr TypeAt<I> clampTo(TypeAt<I> v) {
    return std::clamp(v, info<I>().min, info<I>().max);
}

constexpr Values defaults() {
    Values v{};
    forEach([&](auto idx) { at<idx>(v) = info<idx>().fallback; });
    return v;
}

/// A stored set as the station takes it: every value clamped into its range (a record of another
/// layout or a corrupted one reads as the defaults - its CRC fails).
constexpr Values sanitized(Values v) {
    forEach([&](auto idx) { at<idx>(v) = clampTo<idx>(at<idx>(v)); });
    return v;
}

static_assert([] {
    bool ok = true;
    forEach([&](auto idx) {
        auto const& i = info<idx>();
        ok            = ok && i.min <= i.fallback && i.fallback <= i.max && raw(i.step) > 0;
    });
    return ok;
}());

// -- a host's editor: the numbers a screen shows and a user types ------------------------------------------------

/// Tunable `i`'s Info as raw() counts.
struct View {
    std::string_view name;
    std::string_view unit;
    std::uint8_t     decimals;
    std::int32_t     min;
    std::int32_t     max;
    std::int32_t     fallback;
    std::int32_t     step;
    std::string_view help;
};

constexpr View view(std::size_t i) {
    return visitAt(i, [](auto idx) {
        auto const& n = info<idx>();
        return View{n.name,
                    n.unit,
                    n.decimals,
                    raw(n.min),
                    raw(n.max),
                    raw(n.fallback),
                    raw(n.step),
                    n.help};
    });
}

/// Tunable `i` of `v` as a raw() count.
constexpr std::int32_t rawAt(Values const& v,
                             std::size_t   i) {
    return visitAt(i, [&](auto idx) { return raw(at<idx>(v)); });
}

/// Tunable `i` from a raw() count, clamped into what its type holds - not into its range: the station does that and
/// says so (Ack clamped).
constexpr Tunable tunableAt(std::size_t  i,
                            std::int32_t r) {
    return visitAt(i, [&](auto idx) {
        using Rep = typename TypeAt<idx>::rep;
        constexpr std::int64_t lo{std::numeric_limits<Rep>::min()};
        constexpr std::int64_t hi{std::numeric_limits<Rep>::max()};
        return tunable<idx>(
          fromRaw<TypeAt<idx>>(static_cast<std::int32_t>(std::clamp<std::int64_t>(r, lo, hi))));
    });
}

}   // namespace Remote
