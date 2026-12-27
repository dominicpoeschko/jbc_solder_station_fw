#pragma once
// How long one ADC result takes, as Temp::adcinit (src/Temperature.hpp) sets the ADC up: for what must stay clear of
// the conversions' interrupts (HalfCycleTimer::quietFor, the 1-Wire slots) and for the heater's timing (the switch-on
// waits for the tip result after each crossing).
//
// SAM D21 DS40001882L:
// - GCLK_ADC is GCLK0 at 48 MHz (HW::ClockSettings::peripheryClockInit; GCLK_ADC at most 48 MHz, Table 37-7),
//   CTRLB.PRESCALER DIV32: CLK_ADC 1.5 MHz, inside f_CLK_ADC 30..2100 kHz (Table 37-24). Until 2026-11-07 DIV8, 6 MHz,
//   ~3x the maximum: none of the ADC's accuracy figures (Tables 37-24..37-31) applied, and the tip factor was tuned
//   there (plans/jbc_measurement_control/measurement.md, "Q2").
// - SAMPCTRL.SAMPLEN 4: sampling (SAMPLEN + 1) / 2 CLK_ADC = 1.67 us (33.8.4), over the 250 ns minimum (Table 37-24);
//   the source is C53 (1 nF behind R42 560R), so the length hardly matters.
// - One sample, single shot: 1 + RESOLUTION / 2 + DelayGain CLK_ADC (33.6.3; DelayGain 1 single-ended at gain 1x,
//   Table 33-1) plus SAMPLEN / 2 of the longer sampling: 10 cycles, 6.67 us.
// - AVGCTRL.SAMPLENUM `samples` (4 or 64), ADJRES 0, CTRLB.RESSEL 16BIT (33.6.6, Table 33-2):
//   - 4 samples accumulate to 14 bits unshifted;
//   - 64 samples accumulate to 18 bits, shifted right by 2;
//   - `resultScale` brings either to the scale of the 16-sample sum before (full scale 65520), so the tip
//     calibration and the current guard's counts keep their meaning.
//   - 4 samples take 27 us right after the crossing. 64 over 427 us averaged the front end's noise (~0.30 -> 0.13 °C
//     RMS a conversion, estimated: measurement.md "Q3"), but reach where the heater winding's potential is no longer
//     near zero.
// - The correction stage (CTRLB.CORREN) stays off: OFFSETCORR/GAINCORR are global (the current channel would get the
//   tip's gain) and cost 13 CLK_ADC a conversion (33.6.10); the tip's calibration is TipReading::Calibration.
// The bench owes the measured edge-to-interrupt times (plans/jbc_measurement_control/run_sheet.md).
#include "HWConfig.hpp"

#include <chrono>
#include <cstdint>

namespace AdcTiming {

inline constexpr std::uint32_t prescaler = 32;
inline constexpr std::uint32_t clockHz   = HW::clockSpeedValue / prescaler;
static_assert(clockHz >= 30'000 && clockHz <= 2'100'000,
              "f_CLK_ADC 30..2100 kHz (SAM D21 Table 37-24)");

inline constexpr std::uint8_t samplen = 4;
/// 4 since 2026-11-09 (dominic: "measure as close as possible to the zero crossing, otherwise you only measure
/// garbage"): 27 us after the crossing, the window of the original 16 samples at 6 MHz; 64 spread one result over
/// 0..427 us, where the heater winding's potential the cartridge rides on is no longer near zero.
inline constexpr std::uint32_t samples = 4;
static_assert(samples == 4 || samples == 64,
              "Temp::adcinit writes SAMPLENUM for these two");

/// RESULT times this = the 16-bit scale of the 16-sample sum every count in the firmware means (the tip
/// calibration, the current guard): up to 16 samples the sum is not shifted, 64 are shifted right by 2 (Table 33-2).
inline constexpr std::uint16_t resultScale
  = samples <= 16 ? static_cast<std::uint16_t>(16 / samples) : 1;

/// CLK_ADC cycles of one sample, twice over (SAMPLEN counts half cycles): 2 x (1 + 12/2 + 1) + SAMPLEN.
inline constexpr std::uint32_t halfCyclesPerSample = 2 * (1 + (12 / 2) + 1) + samplen;

/// One result: every sample of the accumulation, start to RESRDY (the start's synchronisation and the interrupt's entry
/// come on top: HalfCycleTimer keeps a margin).
inline constexpr std::chrono::nanoseconds conversion{static_cast<std::int64_t>(
  std::uint64_t{samples} * halfCyclesPerSample * 1'000'000'000ULL / (2ULL * clockHz))};
static_assert(samples != 64
                || (conversion > std::chrono::microseconds{420}
                    && conversion < std::chrono::microseconds{430}),
              "64 samples of 10 cycles at 1.5 MHz: 427 us");
static_assert(samples != 4
                || (conversion > std::chrono::microseconds{26}
                    && conversion < std::chrono::microseconds{27}),
              "4 samples of 10 cycles at 1.5 MHz: 26.7 us");

}   // namespace AdcTiming
