#pragma once
// What the station's uc_log::metric lines carry: mp-units quantities, the unit taken from the type (dominic,
// 2026-11-07: "the logger in metrics should be able to handle MP units" - the printer scales a prefixed unit for its
// display). A std::chrono duration goes out as a quantity in microseconds, a count per second as a frequency.
#include <chrono>
#include <cstdint>
#include <mp-units/systems/si.h>

namespace MetricUnits {

namespace si = mp_units::si;

using Micros    = mp_units::quantity<si::micro<si::second>, std::int32_t>;
using PerSecond = mp_units::quantity<si::hertz, std::uint32_t>;

/// A duration in whole microseconds (a 64-bit division of a 48 MHz count: the 1 Hz report only).
template<typename Rep,
         typename Period>
constexpr Micros micros(std::chrono::duration<Rep,
                                              Period> d) {
    return Micros{
      static_cast<std::int32_t>(std::chrono::duration_cast<std::chrono::microseconds>(d).count()),
      si::micro<si::second>};
}

/// How many a second: loop turns, heated half-cycles.
constexpr PerSecond perSecond(std::uint32_t n) { return PerSecond{n, si::hertz}; }

}   // namespace MetricUnits
