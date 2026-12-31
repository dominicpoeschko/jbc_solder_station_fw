#pragma once
// The tip conversion as a temperature, and the PID's output as heated half-cycles, in integers: the ADC interrupt
// runs on a Cortex-M0+ without an FPU or a divider, where every float operation is a library call of ~100 cycles
// (notes/bench.md "The main loop's cost"). Shared by Temp (src/Temperature.hpp) and the host tests.
#include <algorithm>
#include <cstdint>
#include <mp-units/systems/si.h>

namespace TipReading {

namespace si                    = mp_units::si;
inline constexpr auto centiDegC = si::centi<si::degree_Celsius>;
/// A tip temperature - the tip minus the cold junction, no cold-junction compensation - or a difference, in 0.01 °C.
using Centi = mp_units::quantity<centiDegC, std::int32_t>;

constexpr Centi centi(std::int32_t v) { return Centi{v, centiDegC}; }

constexpr std::int32_t count(Centi c) { return c.numerical_value_in(centiDegC); }

/// 2^-15 of 0.01 °C: the unit of the calibration's gain - a count times it is a Q15 of centidegrees, so the conversion
/// is one multiply and a shift.
inline constexpr auto centiDegCQ15 = mp_units::mag_ratio<1, 32'768> * centiDegC;
/// What one count of the tip result is worth (the ADC's 16-bit scale: 64 samples accumulated, shifted right by 2).
using PerCount = mp_units::quantity<centiDegCQ15, std::uint16_t>;
/// The calibration's offset as stored and sent: +-327 °C in 0.01 °C.
using Offset = mp_units::quantity<centiDegC, std::int16_t>;

/// The tip reading = offset + count x perCount (plans/jbc_measurement_control/measurement.md, "Q4"): a two-point
/// calibration on the station gives both. The offset holds the cold junction's assumed temperature (nothing on the
/// board measures it) and the chain's offset in one; the reading stays "the tip as calibrated", not compensated.
struct Calibration {
    PerCount perCount;
    Offset   offset;

    constexpr bool operator==(Calibration const&) const = default;
};

/// Today's factor, tuned on a station before any calibration (CLAUDE.md "Board facts"): 0.01115 °C a count = 1.115
/// centidegrees, as 36536 / 2^15 = 1.1149902 (0.001 % low, 0.014 °C at the top of the range), no offset. An
/// uncalibrated station reads with it.
inline constexpr Calibration defaultCalibration{
  .perCount = PerCount{std::uint16_t{36'536}, centiDegCQ15},
  .offset   = Offset{      std::int16_t{0},    centiDegC}
};

/// What a calibration may be: half today's gain up to the 16 bits (1.79x) - every 16-bit count times it fits 32
/// bits -, an offset within +-150 °C. Wider is a measurement gone wrong (the front end's gain is 210 +- ~1 %, the
/// thermocouple's 16.7 to ~22 uV/°C: 0.76x..1x of today's; the offsets in the measurement plan add up to tens of °C).
inline constexpr PerCount minPerCount{std::uint16_t{18'268}, centiDegCQ15};
inline constexpr PerCount maxPerCount{std::uint16_t{0xFFFF}, centiDegCQ15};
inline constexpr Offset   maxOffset{std::int16_t{15'000}, centiDegC};
static_assert(0xFFFFULL * 0xFFFFULL + (1ULL << 14U) <= 0xFFFF'FFFFULL,
              "every 16-bit count times every gain fits 32 bits");

constexpr bool valid(Calibration const& c) {
    return c.perCount >= minPerCount && c.perCount <= maxPerCount && c.offset >= -maxOffset
        && c.offset <= maxOffset;
}

/// One tip result as a temperature: a multiply, a shift and an add (the tip interrupt, every crossing).
constexpr Centi temperature(std::uint16_t      count,
                            Calibration const& cal) {
    auto const k = std::uint32_t{cal.perCount.numerical_value_in(centiDegCQ15)};
    return centi(static_cast<std::int32_t>((std::uint32_t{count} * k + (1U << 14U)) >> 15U)
                 + std::int32_t{cal.offset.numerical_value_in(centiDegC)});
}

/// The two-sample mean the PID and the guard's reading see: the conversion now and the one before (the two
/// polarities of the mains: an offset that follows them cancels).
constexpr Centi mean(Centi a,
                     Centi b) {
    return centi((count(a) + count(b)) / 2);
}

/// Whole degrees as a temperature.
constexpr Centi degrees(std::int32_t c) { return centi(c * 100); }

/// |a - b|.
constexpr Centi distance(Centi a,
                         Centi b) {
    return a > b ? a - b : b - a;
}

}   // namespace TipReading
