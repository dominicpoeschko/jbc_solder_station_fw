//
// Created by patrick on 1/28/22.
//

#pragma once

#include <chrono>
#include <cstdint>
#include <mp-units/systems/si/constants.h>

namespace timingConfig {
constexpr auto menuTimeOut{std::chrono::seconds{5}};
constexpr auto failTimeOut{std::chrono::hours{1}};
constexpr auto standbyTimeOut{std::chrono::minutes{5}};
constexpr auto sleepTimeOut{std::chrono::seconds{0}};
constexpr auto maxRuntime{std::chrono::hours{1}};
}   // namespace timingConfig

/// The heater's guards beyond the timeouts (Temp, Application). None is tried on a station yet: the numbers are
/// first guesses, chosen to stay clear of normal soldering (a JBC tip recovers in seconds at full power).
namespace safetyConfig {
namespace si = mp_units::si;

/// A temperature as the tip reading has it (the tip minus the cold junction), and a temperature difference: degrees
/// Celsius (an offset unit: built with delta<>, a difference from the ice point).
constexpr auto celsius(int v) { return mp_units::delta<si::degree_Celsius>(v); }

// The tip guard (src/TipGuard.hpp): any of these latches the heater off until a power cycle. Where the numbers come
// from - checked: JBC's T245 station range 90..450 °C at 130 W (jbctools.com CD-2BQE page; TME, Bürklin listings);
// the D21 ADC (DS40001882L). NOT checked: "350 °C in 2 s" (a retailer's listing of the CD-2BQE; JBC's own pages give
// no seconds), i.e. ~165 °C/s from cold at full power - no heat-up of this station or its cartridges is measured.
//
/// Er2 and Er5 judge rise against heat, not time (dominic, 2026-11-07: "judge rise, not time" - a big joint that slowly
/// warms must pass; a dead or stuck sensor, a reading that falls, a low-gain front end must still trip in bounded time).
/// The heat: each heated half-cycle's peak current times its length (the charge Er6 counts), counted at least at
/// nominalPeak - a current sensor that reads low cannot stretch the bounds -, less heatAllowance for every half-cycle,
/// so regulating at idle (8-17 % duty simulated, also a PD's droop below the setpoint) owes nothing. The rise: the
/// reading through an exponential mean of 1/2^riseAverageShift a conversion (~0.3 s at 50 Hz), so noise and the
/// heat pulses' ripple are no rise. Both start over when the mean reaches the setpoint (within reachedWithin): the
/// station got what it asked for.
///
/// Er2: noRiseCharge of heat, and the mean has not risen riseMin above its lowest since it last rose (or reached the
/// setpoint) - a stuck or dead sensor that reads hot, a reading that falls. Er5: unreachedCharge of heat without
/// reaching the setpoint - a reading that creeps up riseMin at a time and never gets there (too little gain).
///
/// How long a lying sensor heats at full power in open air (dominic: there a tip glows and burns up in ~20 s), from
/// the break, on the plant fitted to that figure (tests/heater_control_test.cpp, control.md), against before:
/// - before (2026-11-01..07): Er2 +20 °C within 15 s, Er5 30 s of full power; the first heat-based Er2/Er5 (an hour of
///   2026-11-07) 25 s / 76 s - too long;
/// - now, the heater's PTC seen (alpha 0.002..0.006/K): stuck or creeping 2.6-4.3 s (Er2, the current: the copper at
///   490-540 °C), falling 7.8-9.0 s (the short budget once the current shows the heater heating up: 610-635 °C), half
///   the gain 4.7-7.4 s (560-630 °C);
/// - the PTC not seen (alpha 0, a pulled tip, a boot without a heat-up): 7.4-9.0 s, every failure (the short budget,
///   the copper at 620-630 °C);
/// - not caught: half the gain with alpha <= ~0.0015/K (its current moves less than the mains band allows - the copper
///   regulated at ~680 °C), and as before half the gain from boot (it looks like a heavier cartridge);
/// - unchanged: a cold reading Er1 1 s, a frozen conversion Er3 0.5-1 s, a third of the gain from cold Er6 ~1 s, over
///   range Er4 50 ms.
/// The long budgets (noRiseCharge 34 s, unreachedCharge 102 s of full power over the allowance) only with the PTC
/// seen and the current showing the heat leaving: a heavy joint passes (the 40 s 60 J/K plane), and a joint that draws
/// more than the heater gives (the fitted heater is ~60 W hot: a 0.2 W/K plane on the 2.4 J/K cartridge) drags a
/// healthy tip down like a sinking sensor and trips. With ki 0 (a PD over the remote) a long heavy load droops
/// without rising and can latch Er2.
constexpr auto nominalPeak{
  7.8 * si::ampere};   // CD-2BQE 130 W at 23.5 V, x sqrt 2 (unchecked for this station)
constexpr auto heatAllowance{
  3.1
  * si::
    ampere};   // 40 % of nominalPeak: above every simulated idle duty (8-30 %, 450 °C on the fitted plant)
constexpr std::uint32_t riseAverageShift{5};
constexpr auto riseMin{celsius(3)};   // 16 sigma of the mean's noise for 2 °C RMS a conversion
constexpr auto noRiseCharge{160.0 * si::ampere * si::second};
constexpr auto reachedWithin{celsius(2)};
constexpr auto unreachedCharge{480.0 * si::ampere * si::second};
///
/// The heater's own temperature in its current (dominic, 2026-11-07: "consider also the current flow into the error -
/// at 100 % heat an in open air tip starts to glow and burn up in around 20 s"): the heater is PTC, so in open air at
/// full power it heats, its resistance rises and the peak current falls; into a joint the heat leaves, the heater stays
/// cool and the current stays. A sensor that lies (stuck, falling, creeping, too little gain) at full power in open
/// air must be cut well before the ~20 s to glowing: <= 10 s.
/// - Er2 (also) runaway: in a full-power stretch from a hot reading (>= fastCheckBelow; a cold start re-anchors there -
///   below, Er1 and Er6 judge), the peak current against its mean over the stretch's first runawayRefHalfCycles: it
///   may fall as far as the reading's rise explains (at runawayAllowAlpha, more PTC than any cartridge is assumed to
///   have) and runawayKeep further (the mains may drift 10 % within a stretch). Below: the heater runs away from the
///   reading - Er2. Relative, so the mains voltage and the cartridge's resistance cancel; the reading enters only as a
///   rise, never as an absolute temperature.
/// - The PTC confirmed: a stretch whose reading rose ptcConfirmRise while the current fell ptcConfirmFall (from cold
///   to 160 °C: alpha >= ~0.0012/K; 210 -> 350 °C: >= ~0.0017/K). Until then (after a boot, a pulled tip, Er7/Er10)
///   the current is not trusted and Er2 / Er5 take unconfirmedCharge: ~9.5 s at nominalPeak - a joint that needs more
///   heat before its reading rises trips; requirement "<= 10 s" wins over a heavy joint without a seen PTC.
/// The PTC coefficient of a C245 heater is unchecked (no JBC data): the simulation (control.md "Er2 by the current")
/// fits the cold power per alpha to dominic's 20 s glow figure and holds for 0.001..0.006/K; at 0 the current says
/// nothing and only the unconfirmed budget bounds a broken sensor.
constexpr std::uint32_t runawaySettleHalfCycles{
  40};   // ~0.4 s: the heater's lead at full power settles first
constexpr std::uint32_t runawayRefHalfCycles{8};
constexpr auto          runawayAllowAlpha{0.006};   // 1/K
constexpr std::uint32_t runawayKeepPercent{75};
/// The long Er2 / Er5 budgets only while the current shows the heat leaving: once it has fallen to this share of what
/// the reading explains, the heater is heating up - the short budget, PTC seen or not (a falling reading with a weak
/// PTC: 13 s to the runaway alone at alpha 0.001/K, the copper at ~710 °C).
constexpr std::uint32_t heatingUpPercent{85};   // below the mains' 10 % band
constexpr auto          ptcConfirmRise{celsius(140)};
constexpr std::uint32_t ptcConfirmFallPercent{15};
constexpr auto          unconfirmedCharge{35.0 * si::ampere * si::second};
/// From a cold reading (below fastCheckBelow) at full power the rule is fastMinRise within fastRiseWindow: 15 °C/s
/// is 1/11 of the unchecked ~165 °C/s, so a cartridge ten times slower still passes, and a dead sensor costs at most
/// one second of full power (the tip gains <= ~165 °C: no burn, the 130 W is the station's rated output).
constexpr auto fastRiseWindow{std::chrono::seconds{1}};
constexpr auto fastMinRise{celsius(15)};
/// Below the melting point of the usual solders (SnPb 183 °C, SAC ~217 °C): a tip this cold is not held back by a
/// joint, its stall at full power is the sensor's. Judgement, not measured.
constexpr auto fastCheckBelow{celsius(150)};
/// The heater on for at least stuckMinHeatedNum/stuckMinHeatedDen of the conversions in a stuckWindow, and the raw
/// result (16 samples summed, DS40001882L Table 33-2) spans no more than stuckMaxSpanRaw: a frozen ADC or a front
/// end at a rail. A live chain cannot be that quiet: the ADC alone has 1.0 mV RMS noise (Table 37-28, typ., no min
/// given) and an LSB of at most VREF/4096 = 0.73 mV (VREF <= VDDANA - 0.6 V = 3.0 V, Table 37-24) - >= 1.4 LSB per
/// sample, ~5.5 LSB RMS in the sum, a span of ~20 over the >= 25 conversions of a window. A cold healthy tip that
/// clips at 0 (the offset error, up to -5 mV) leaves 0 within the window once a quarter of it heats.
constexpr auto          stuckWindow{std::chrono::milliseconds{500}};
constexpr std::uint32_t stuckMaxSpanRaw{2};
constexpr std::uint32_t stuckMinHeatedNum{1};
constexpr std::uint32_t stuckMinHeatedDen{4};
/// Above the JBC maximum of 450 °C and the knob's 512 °C (ApplicationConfig.hpp RotaryEncoder), below the reading of
/// ADC full scale, 65520 x 0.01115 °C (TipReading::temperature) = 730 °C - where an open thermocouple goes if the front end
/// pulls up (the schematic is not here: unchecked). overRangeConversions in a row (50 ms at 50 Hz), so one disturbed
/// conversion is not a fault; not while the remove signal says the tip is out of the handle. The schematic puts 1 MOhm
/// from each thermocouple input to ground (R38, R39) in front of the LT1789 (Ref at ground), but a pulled cartridge
/// does not leave TC+ open: it sits on the floating heater winding through the closed Tip1Sw and its conversions jump
/// with the mains polarity (Er10, below; measured 2026-11-06) - Er4 is a front end driven high or a tip really that hot.
constexpr auto          overRange{celsius(600)};
constexpr std::uint32_t overRangeConversions{5};
/// Er4 clears by itself (dominic, 2026-11-01): the reading at or below overRangeResume (50 °C of hysteresis, so a
/// reading on the edge does not toggle) without a break for overRangeRecoverHold, the heater off all the time. 3 s:
/// a contact that flickers while a tip is pushed in or the cable is moved breaks it in milliseconds to tenths of a
/// second, and any implausible conversion starts the hold again; a person seating a tip takes longer than 3 s anyway.
/// Judgement, not measured.
constexpr auto overRangeResume{celsius(550)};
constexpr auto overRangeRecoverHold{std::chrono::seconds{3}};
/// Er10 jumping: two tip conversions in a row (one half-cycle apart: 10 ms at 50 Hz, 8.3 ms at 60 Hz) apart by more
/// than jumpMax, jumpConversions times in a row - the reading is not a temperature. Measured on the station
/// (2026-11-06, sanitize build, cartridge out of the handle): the raw conversions alternate with the mains polarity
/// between ~10075 and ~55520 (112 and 619 °C), and the two-sample mean the PID and Er4 get is a steady 365.7 °C. TC+
/// is not open then: Tip1Sw is closed all the time (Temp::switchOff), so TIP1_TC sits on the floating 24 V winding
/// (AC2) with 1 MOhm (R38) to GND, and the winding's common mode moves with the mains. A real tip changes by ~1.7 °C
/// per half-cycle at the unchecked ~165 °C/s heat-up, so 100 °C is ~60 times that. Heated and unheated half-cycles
/// come in bursts (Temp: the on-cycles, then the off-cycles of each 10), so an offset the heat leaves in the next
/// reading jumps at most twice per burst, never 5 times in a row; one disturbed conversion jumps twice (there and
/// back). Held, not latched (dominic, 2026-11-01: a pulled tip must not latch): clears after jumpRecoverHold without a
/// jump. Not while the remove signal says the tip is out of the handle (as Er4).
constexpr auto          jumpMax{celsius(100)};
constexpr std::uint32_t jumpConversions{5};
constexpr auto          jumpRecoverHold{std::chrono::seconds{3}};

// The heater current (Temp::lastCurrentVal; kvasir_work's jbc_solder_station_hw schematic: U18 ACS725xLCTR-20AB in the
// TIP_COM path, supplied from +3.3VA, VIOUT to PB09/AIN3; VREFB = PA04 = +2V5 from U19 LM4040-2.5). The 3.3 V part is
// the ACS725LLCTR-20AB (~/datasheeds/other/ACS725_datasheet.pdf, Selection Guide and "xLLCTR-20AB Performance
// Characteristics"): 66 mV/A, zero output VCC x 0.5, offset <= +-30 mV, noise 27 mA RMS, output 0.3 .. VCC - 0.3 V.
// The current is AC: one sign per half-cycle, so the checks use |raw - zero|. The ADC clips at +12.9 A ((2.5 - 1.65) V
// / 66 mV/A): a clipped peak counts less charge - Er6 gets less sensitive, never trips falsely for it.
//
/// 66 mV/A x 65520 / 2.5 V (16 samples summed, DS40001882L Table 33-2).
constexpr auto currentRawPerAmp{(0.066 * 65520.0 / 2.5) / si::ampere};
/// The zero (VCC x 0.5) as the ADC sees it with VCC anywhere in the ACS725's 3.0 .. 3.6 V supply range and its +-30 mV
/// offset: 1.47 .. 1.83 V. Outside: the sensor or its supply is broken (Er8). The +3.3VA tolerance (LM3940) is not
/// checked: the window takes the sensor's whole supply range instead.
constexpr std::uint32_t currentZeroMinRaw{static_cast<std::uint32_t>(1.47 * 65520.0 / 2.5)};
constexpr std::uint32_t currentZeroMaxRaw{static_cast<std::uint32_t>(1.83 * 65520.0 / 2.5)};
/// The zero is the median of the first currentZeroSamples half-cycles after the boot with the heater off (80 ms at
/// 50 Hz; nothing heats before; even, so a stuck switch's alternating +-I splits 4/4), then follows its drift on unheated half-cycles at 1/currentZeroFollowDiv a sample.
constexpr std::uint32_t currentZeroSamples{8};
static_assert(currentZeroSamples % 2 == 0,
              "a stuck switch's alternating samples must split evenly around the median");
constexpr std::uint32_t currentZeroFollowDiv{16};
/// Er7 below noCurrent at the peak for noCurrentHalfCycles heated half-cycles in a row (50 ms at 50 Hz - before Er3's
/// 500 ms and Er1's 1 s could take a pulled tip for a broken sensor). 0.5 A is 18 x the sensor's 27 mA RMS noise and
/// far below a working cartridge: ~2.5 Ohm (community measurements of C245 heaters, not a JBC datasheet) at a 24 V
/// transformer's 34 V peak is ~13 A. A probe half-cycle every noCurrentProbePeriod (1 % duty) finds the heater again.
constexpr auto          noCurrent{0.5 * si::ampere};
constexpr std::uint32_t noCurrentHalfCycles{5};
constexpr auto          noCurrentProbePeriod{std::chrono::seconds{1}};
/// Er6, from a cold reading (below fastCheckBelow): over riseChargeWindow of peak current x time the reading must
/// rise at least minRisePerCharge per A s. The rise per A s at the peak is V_rms / (sqrt 2 x C) - the heater's
/// resistance cancels; C is the tip's heat capacity. Nominal, from the unchecked 165 °C/s at JBC's 130 W / 23.5 V
/// (CD-2BQE): C = 0.79 J/K, 21 °C per A s. The minimum is 0.4 of that: a front end with 1/3 of the gain trips, a
/// cartridge up to ~2.3 x heavier passes - a heavier one gives the same signature as a lower gain and trips too (no
/// check on reading and current can tell them apart). A 48 V transformer doubles the rise per A s: the check gets
/// less sensitive there, it does not trip falsely. The window, 7.8 A s, is ~1 s at the nominal 7.8 A peak.
constexpr auto riseChargeWindow{7.8 * si::ampere * si::second};
/// Er6 judges a window only when it starts below riseChargeBelow: the losses must be small against the heating, or a
/// tip in a joint looks like too little rise (the test model: a tip 50 °C over the cold junction loses ~10 °C/s in air
/// against 165 °C/s of heating; windows started at 130 °C in a joint fell to ~7.5 °C per A s and tripped). One window
/// from cold, ~0 -> 150 °C for a healthy tip. Judgement on a model, not measured.
constexpr auto riseChargeBelow{celsius(50)};
constexpr auto minRisePerCharge{mp_units::delta<si::degree_Celsius>(8.4)
                                / (si::ampere * si::second)};
/// Er9: current above noCurrent at the peak of currentWhileOffHalfCycles unheated half-cycles in a row, or of one mains
/// polarity's in a row; a heated half-cycle ends every run. 3 (30 ms at 50 Hz when both polarities conduct, 50 ms when
/// one MOSFET of the switch's pair is shorted and the other's body diode carries one polarity - plans/jbc_stuck_switch): the
/// sensor's noise cannot reach 0.5 A (18 sigma of its 27 mA RMS) even once; the switch-off edge is not in the sample -
/// the heater goes off >= 600 us before the crossing (Temp::turn, waitHeaterTurnOff) or at it (the late switch-off),
/// the sample is at the next peak ~5 ms later, the ACS725 settles in 4 us (response time, datasheet "Common Electrical
/// Characteristics"); 3 in a row leaves room for two disturbed conversions (the mux has just switched to AIN3, EMI).
/// At boot the zero is the median of 8 unheated samples: a stuck switch's +-I alternates and cancels there and the
/// samples after it trip; a one-polarity one puts it at half its current - outside currentZeroMin/MaxRaw (Er8) for a
/// cartridge's (3.9 A x 66 mV/A = 0.26 V), else the samples after it trip.
constexpr std::uint32_t currentWhileOffHalfCycles{3};
/// The longest gap counted between two heated current samples (a missed conversion counts one half-cycle at 50 Hz).
constexpr auto maxHalfCycle{std::chrono::milliseconds{10}};
/// The current conversion at the peak takes tens of microseconds; one that has not come after this switches the
/// heater off (Temp::turn, State::wait_current).
constexpr auto currentConversionTimeOut{std::chrono::milliseconds{2}};
/// A zero crossing's conversion this long after the switch-on, the heater still on: the half-cycle timer's switch-off
/// did not come first, the ADC interrupt does it (Temp::adcCallback). Under a half-cycle at 60 Hz (8.3 ms), far above the
/// noise right after the switch-on.
constexpr auto lateSwitchOffAfter{std::chrono::milliseconds{7}};
/// The transformer (MAX31820, README: "> 50 °C -> turn off"): heater held off above transformerMax, on again
/// below transformerResume. No reading (sensor failed) holds nothing.
constexpr auto transformerMax{celsius(50)};
constexpr auto transformerResume{celsius(45)};
}   // namespace safetyConfig
