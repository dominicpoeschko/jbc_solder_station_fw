#pragma once
// The units on the wire (remote/Protocol.hpp) and in the tunables (remote/Tunables.hpp): every quantity carries its
// unit in its type (kvasir_work rule, 2026-11-07) - durations as std::chrono durations, temperatures and gains as
// mp-units quantities, each with the narrow rep a frame needs; aglio sends their number (AGLIO_USE_MP_UNITS). Counts
// and raw ADC results stay integers.
#include <chrono>
#include <cstdint>
#include <mp-units/systems/si.h>

namespace Protocol {

namespace si = mp_units::si;

inline constexpr auto deciDegC = si::deci<si::degree_Celsius>;
/// The tip, the setpoint, the transformer.
using DeciDegC = mp_units::quantity<deciDegC, std::int16_t>;
/// The knob, the tunables, the EEPROM's.
using DegC = mp_units::quantity<si::degree_Celsius, std::uint16_t>;
/// 64 bits: a uint32 of ms wrapped at 49.7 days.
using Uptime    = std::chrono::duration<std::uint64_t, std::milli>;
using Seconds16 = std::chrono::duration<std::uint16_t>;
using Seconds32 = std::chrono::duration<std::uint32_t>;
using Millis16  = std::chrono::duration<std::uint16_t, std::milli>;
using Micros16  = std::chrono::duration<std::uint16_t, std::micro>;
using Micros32  = std::chrono::duration<std::uint32_t, std::micro>;

/// A heater current, signed (the ACS725's +-20 A fit).
using MilliAmps16 = mp_units::quantity<si::milli<si::ampere>, std::int16_t>;

/// The heater PID's gains: half-cycles of heat per degree of error (kp), per degree and second of it (ki), per
/// degree a second the tip moves (kd) - in thousandths, as Kvasir::Control::Pid's integral form counts them
/// (ApplicationConfig.hpp HeaterPid: GainUnit std::milli).
inline constexpr auto perDegC       = mp_units::one / si::degree_Celsius;
inline constexpr auto perDegCSecond = mp_units::one / (si::degree_Celsius * si::second);
inline constexpr auto secondPerDegC = si::second / si::degree_Celsius;
template<auto U>
inline constexpr auto milliOf = mp_units::mag_ratio<1, 1000> * U;
using Kp                      = mp_units::quantity<milliOf<perDegC>, std::uint16_t>;
using Ki                      = mp_units::quantity<milliOf<perDegCSecond>, std::uint16_t>;
using Kd                      = mp_units::quantity<milliOf<secondPerDegC>, std::uint16_t>;

/// The PID's output: hundredths of a half-cycle of heat (0..1000 = 0..10 half-cycles of a window).
inline constexpr auto hundredths = mp_units::mag_ratio<1, 100> * mp_units::one;
using HalfCycles100              = mp_units::quantity<hundredths, std::uint16_t>;

constexpr DegC degC(std::uint16_t c) { return DegC{c, si::degree_Celsius}; }

}   // namespace Protocol
