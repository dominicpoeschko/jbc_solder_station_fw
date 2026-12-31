#pragma once
// What the station's front shows and sounds: the status LED's looks, the buzzer's tunes and the digits. Shared by the firmware, the
// wire (Status carries it) and the tui's picture of the front; what is shown when: src/Signals.hpp. Nothing of the chip in here.
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <mp-units/systems/si.h>
#include <span>

namespace Front {

/// The status LED. Movement: something is going on; steady: it has settled - so it reads without telling the colours apart.
enum class Led : std::uint8_t {
    off,        ///< switched off and cold
    empty,      ///< nothing plugged in
    found,      ///< a tool was found
    heating,    ///< on its way to the setpoint
    ready,      ///< at the setpoint
    sleep,      ///< in the stand
    changing,   ///< the tip is out, in the changer
    warning,    ///< heater off soon, or held for a fault that clears by itself
    hot,        ///< heater off, the tip is still hot
    failed,     ///< a fault that only a power cycle clears
    ended,      ///< the 1 h switch-off
};
inline constexpr std::size_t leds = 11;

/// A colour, 0 off and 1..192 as 0.125..24 mA, and how it moves: `period` 0 is steady, `on` includes the rise.
struct Light {
    std::uint8_t              r{};
    std::uint8_t              g{};
    std::uint8_t              b{};
    std::chrono::milliseconds period{};
    std::chrono::milliseconds on{};
    std::chrono::milliseconds rise{};
    std::chrono::milliseconds fall{};

    constexpr bool operator==(Light const&) const = default;
};

constexpr Light light(Led led) {
    using namespace std::chrono_literals;
    switch(led) {
    case Led::off:   break;
    case Led::empty: return {.r = 1, .g = 1, .b = 1};
    case Led::found: return {.r = 4, .g = 4, .b = 4};
    case Led::heating:
        return {.r      = 6,
                .g      = 2,
                .b      = 0,
                .period = 1664ms,
                .on     = 832ms,
                .rise   = 768ms,
                .fall   = 768ms};
    case Led::ready:    return {.r = 0, .g = 4, .b = 0};
    case Led::sleep:    return {.r = 0, .g = 0, .b = 4};
    case Led::changing: return {.r = 2, .g = 0, .b = 3};
    case Led::warning:  return {.r = 4, .g = 3, .b = 0, .period = 1024ms, .on = 512ms};
    case Led::hot:
        return {.r      = 6,
                .g      = 0,
                .b      = 0,
                .period = 3072ms,
                .on     = 1536ms,
                .rise   = 1408ms,
                .fall   = 1408ms};
    case Led::failed: return {.r = 10, .g = 0, .b = 0, .period = 384ms, .on = 192ms};
    case Led::ended:  return {.r = 10, .g = 0, .b = 0, .period = 2048ms, .on = 128ms};
    }
    return {};
}

/// The buzzer. Only what is missed by looking elsewhere, never at every joint.
enum class Sound : std::uint8_t {
    none,
    found,         ///< a tool was found: up
    ready,         ///< at the setpoint after a heat-up
    standbySoon,   ///< heater off in 30 s
    endSoon,       ///< the 1 h switch-off in 5 min, 1 min
    held,          ///< the heater is held for a fault
    failed,        ///< off until a power cycle
    on,            ///< the sound was switched on at the knob
};

using Hertz = mp_units::quantity<mp_units::si::hertz, std::uint16_t>;

struct Note {
    Hertz                     pitch;   ///< 0: a rest
    std::chrono::milliseconds length;
};

namespace Detail {
    using namespace std::chrono_literals;

    constexpr Hertz hz(std::uint16_t v) { return Hertz{v, mp_units::si::hertz}; }

    /// 4 kHz is where the buzzer is loudest (TDK PS1240P02BT: 70 dB at 4 kHz, 3 V, 10 cm). High: good news; low: a warning.
    inline constexpr Hertz high = hz(4000);
    inline constexpr Hertz mid  = hz(3000);
    inline constexpr Hertz low  = hz(1300);
    inline constexpr Hertz rest = hz(0);

    inline constexpr std::array found{
      Note{ mid, 60ms},
      Note{rest, 30ms},
      Note{high, 80ms}
    };
    inline constexpr std::array ready{
      Note{high, 80ms}
    };
    inline constexpr std::array standbySoon{
      Note{low, 200ms}
    };
    inline constexpr std::array endSoon{
      Note{ low, 200ms},
      Note{rest, 120ms},
      Note{ low, 200ms}
    };
    inline constexpr std::array failed{
      Note{ low, 250ms},
      Note{rest, 120ms},
      Note{ low, 250ms},
      Note{rest, 120ms},
      Note{ low, 250ms}
    };
}   // namespace Detail

constexpr std::span<Note const> tune(Sound s) {
    switch(s) {
    case Sound::none:        break;
    case Sound::found:       return Detail::found;
    case Sound::on:
    case Sound::ready:       return Detail::ready;
    case Sound::held:
    case Sound::standbySoon: return Detail::standbySoon;
    case Sound::endSoon:     return Detail::endSoon;
    case Sound::failed:      return Detail::failed;
    }
    return {};
}

/// The three digits. A letter is one that seven segments can show (Kvasir::SegmentDisplay::glyph).
using Text = std::array<char, 3>;

/// The whole front.
struct Shown {
    Text text{' ', ' ', ' '};
    std::uint8_t
         points{};       ///< bit 0 the left digit's: the heated connector, J11 J10 J9 from the left
    bool blink{false};   ///< the text, not the points' meaning
    Led  led{Led::off};

    constexpr bool operator==(Shown const&) const = default;
};

}   // namespace Front
