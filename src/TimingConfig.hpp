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

/// Er10's limit (jumpConversions below) for one tip, and the look for a second tool. Tweezers: 250 °C - behind the diodes of their
/// COM wires each arm's reading differs by the mains half-wave, 25 °C (arm A) to ~100 °C and more (arm B) measured 2026-12-29 with
/// both cold; the mean of two readings, one of each half-wave, is the temperature. An open input alternates by ~645 °C.
constexpr auto jumpMax{celsius(100)};

// The tip guard (src/TipGuard.hpp): any of these latches the heater off until a power cycle. Where the numbers come
// from - checked: JBC's T245 station range 90..450 °C at 130 W (jbctools.com CD-2BQE page; TME, Bürklin listings);
// the D21 ADC (DS40001882L). NOT checked: "350 °C in 2 s" (a retailer's listing of the CD-2BQE; JBC's own pages give
// no seconds), i.e. ~165 °C/s from cold at full power - no heat-up of this station or its cartridges is measured.
//
/// Er1 (below), Er2, Er5 and Er6 judge rise against heat, not time (dominic, 2026-11-07: "judge rise, not time"), and none of them
/// latches on it alone: heat that raised nothing only makes the reading suspect, the SENSOR TEST decides (dominic,
/// 2026-12-29). The heater pauses; a tip whose heat went into a joint cools at once and its reading falls - in open air
/// the heat stays in the tip, and a stuck, dead or creeping reading does not move. No fall: latched. The heater's own
/// current cannot tell the two apart: a real C245 draws 12.24 A cold and 11.99 A at 330 °C (-2 %, measured
/// 2026-12-29); the rules built on a PTC heater's falling current (2026-11-07) would have latched every normal
/// heat-up to 350 °C.
///
/// The heat: each heated half-cycle's peak current times its length, counted at least at nominalPeak - a current
/// sensor that reads low cannot stretch the bounds -, less heatAllowance for every half-cycle, so holding a temperature
/// at idle owes nothing. The rise: the reading through an exponential mean of 1/2^riseAverageShift a conversion that
/// counts (14 a second, HeatFrame.hpp: ~0.6 s). Both start over when the mean reaches
/// the setpoint (within reachedWithin).
///
/// Er2: noRiseCharge of heat (~2 s of full power) and the mean has not risen riseMin above its lowest. Er5:
/// unreachedCharge (~9 s) without reaching the setpoint - a reading that rises and never gets there (too little gain).
/// The sensor test: passed once the reading stands sensorTestFall below its highest since the pause began, failed after
/// sensorTestLimit. The first failed one only asks once more, after a little more heat (noRiseAgainCharge ~1 s for Er1 and
/// Er2, unreachedAgainCharge ~4 s for Er5): a tip lifted off a plane just then neither falls nor has it risen yet - now
/// it rises at once, a dead reading does not. The second one latches; Er6 latches at its first.
/// On the tip fitted to the recorded C245 (plans/jbc_measurement_control/fit_tip.py) the reading runs
/// on for ~0.2 s after full power ends and has fallen 10 °C after 0.35 s in a joint, after 0.5 s with a tip 2.6 x as
/// heavy, after 0.6 s from 30 % duty; in open air it does not fall. A sensor sinking slower than 14 °C/s fails.
/// Not caught: half the gain of a healthy front end from cold or in use - the reading reaches the setpoint with the
/// tip at twice the temperature, and no check here can tell that from a heavier cartridge.
///
/// These numbers depend on the cartridge (Cartridge.hpp): one set each.
struct HeatRules {
    mp_units::quantity<si::ampere>              nominalPeak;
    mp_units::quantity<si::ampere>              heatAllowance;
    mp_units::quantity<si::ampere * si::second> noRiseCharge;
    mp_units::quantity<si::ampere * si::second> noRiseAgainCharge;
    mp_units::quantity<si::ampere * si::second> unreachedCharge;
    mp_units::quantity<si::ampere * si::second> unreachedAgainCharge;
    /// After a sensor test passed on a cold reading: this much heat before Er1, Er2 and Er6 ask again. Tweezers on a big cold ground
    /// plane were asked every 1.5 s and paused for 1 s each time (measured 2026-12-29: 20 of 36 W).
    mp_units::quantity<si::ampere * si::second>                        provenCharge;
    mp_units::quantity<si::degree_Celsius, int>                        sensorTestFall;
    std::chrono::milliseconds                                          sensorTestLimit;
    std::chrono::milliseconds                                          fastRiseWindow;   // Er1
    mp_units::quantity<si::degree_Celsius, int>                        fastMinRise;
    mp_units::quantity<si::ampere * si::second>                        riseChargeWindow;   // Er6
    mp_units::quantity<si::degree_Celsius / (si::ampere * si::second)> minRisePerCharge;
    std::chrono::milliseconds
      heatGap;   // Er6: from one heated half-cycle to the next, a longer one ends its window
    std::chrono::milliseconds                   stuckWindow;   // Er3
    mp_units::quantity<si::degree_Celsius, int> jumpMax;       // Er10
    mp_units::quantity<si::degree_Celsius, int> overRange;     // Er4
    mp_units::quantity<si::degree_Celsius, int> overRangeResume;
};

constexpr std::uint32_t riseAverageShift{3};
constexpr auto          riseMin{
  celsius(3)};   // the mean's noise is ~0.3 °C (1.0 °C RMS a conversion, measured)
constexpr auto reachedWithin{celsius(2)};
/// From a cold reading (below fastCheckBelow) at full power the rule is fastMinRise within fastRiseWindow. The recorded C245
/// leaves the amplifier's floor (~15 °C over the cold junction) after ~0.5 s and reads ~110 °C after 1 s; a dead sensor
/// costs 1.5 s of full power, the tip at ~190 °C.
/// Below the melting point of the usual solders (SnPb 183 °C, SAC ~217 °C): a tip this cold is not held back by a
/// joint, its stall at full power is the sensor's. Judgement, not measured.
constexpr auto fastCheckBelow{celsius(150)};
/// The heater on for at least stuckMinHeatedNum/stuckMinHeatedDen of the conversions in a HeatRules::stuckWindow, and the raw
/// result (16 samples summed, DS40001882L Table 33-2) spans no more than stuckMaxSpanRaw: a frozen ADC or a front
/// end at a rail. A live chain cannot be that quiet: the ADC alone has 1.0 mV RMS noise (Table 37-28, typ., no min
/// given) and an LSB of at most VREF/4096 = 0.73 mV (VREF <= VDDANA - 0.6 V = 3.0 V, Table 37-24) - >= 1.4 LSB per
/// sample, ~5.5 LSB RMS in the sum, a span of ~20 over the >= 25 conversions of a window. A cold healthy tip that
/// clips at 0 (the offset error, up to -5 mV) leaves 0 within the window once a quarter of it heats.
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
constexpr std::uint32_t jumpConversions{5};
constexpr auto          jumpRecoverHold{std::chrono::seconds{3}};

/// Er11 second tool: a cartridge in another connector (SecondTool.hpp: they share shell and COM, it would be heated too).
/// Looked for before a cartridge's first heat and every secondToolLookFrames frames of 70 ms (2.2 s; 3 % of the full power);
/// two looks in a row that see one hold the heater, it clears once every look for secondToolRecoverHold saw none.
constexpr std::uint32_t secondToolLookFrames{32};
constexpr std::uint32_t secondToolLooks{2};
constexpr auto          secondToolRecoverHold{std::chrono::seconds{3}};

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
/// Er6, from a cold reading: over riseChargeWindow of peak current x time (~1.9 s of a C245's full power) the reading must
/// rise at least minRisePerCharge per A s, else the sensor test. The recorded C245 rises 8 .. 10 °C per A s, less over this
/// window (the first ~0.5 s show nothing). The minimum lets a tip twice as heavy pass and suspects a front end with a
/// third of the gain; a tip three times as heavy gives the same signature and in open air trips too (no check on reading
/// and current can tell them apart). At 48 V the rise per A s doubles: the check gets less sensitive, never falsely trips.
/// Er6 judges a window only when it starts below riseChargeBelow: the losses must be small against the heating, or a
/// tip in a joint looks like too little rise (the test model: a tip 50 °C over the cold junction loses ~10 °C/s in air
/// against 165 °C/s of heating; windows started at 130 °C in a joint fell to ~7.5 °C per A s and tripped). One window
/// from cold, ~0 -> 150 °C for a healthy tip. Judgement on a model, not measured.
constexpr auto riseChargeBelow{celsius(50)};
/// A C245, and every cartridge not named yet, at 24 V: 12.0 .. 12.2 A (2026-12-29); the allowance is ~25 % duty, above what
/// holding a temperature in air takes.
constexpr HeatRules c245Rules{.nominalPeak          = 12.0 * si::ampere,
                              .heatAllowance        = 3.1 * si::ampere,
                              .noRiseCharge         = 15.0 * si::ampere * si::second,
                              .noRiseAgainCharge    = 6.0 * si::ampere * si::second,
                              .unreachedCharge      = 65.0 * si::ampere * si::second,
                              .unreachedAgainCharge = 30.0 * si::ampere * si::second,
                              .provenCharge         = 0.0 * si::ampere * si::second,
                              .sensorTestFall       = celsius(10),
                              .sensorTestLimit      = std::chrono::milliseconds{800},
                              .fastRiseWindow       = std::chrono::milliseconds{1500},
                              .fastMinRise          = celsius(15),
                              .riseChargeWindow     = 20.0 * si::ampere * si::second,
                              .minRisePerCharge     = mp_units::delta<si::degree_Celsius>(3.1)
                                                    / (si::ampere * si::second),
                              .heatGap              = std::chrono::milliseconds{50},
                              .stuckWindow          = std::chrono::milliseconds{500},
                              .jumpMax              = jumpMax,
                              .overRange            = overRange,
                              .overRangeResume      = overRangeResume};
/// A C470 at 48 V, ~11 A at the peak and at most 65 % of the half-cycles: ~15 °C/s, from the 24 V pulses of 2026-12-29 (6 °C
/// per 1.1 s) and the model in tests/heater_control_test.cpp. No 48 V heat-up is recorded yet: first values. A dead sensor
/// is latched after ~11 s, from cold with the tip below 140 °C (model); the slow tip needs the longer sensor test.
constexpr HeatRules c470Rules{.nominalPeak          = 10.0 * si::ampere,
                              .heatAllowance        = 2.0 * si::ampere,
                              .noRiseCharge         = 25.0 * si::ampere * si::second,
                              .noRiseAgainCharge    = 15.0 * si::ampere * si::second,
                              .unreachedCharge      = 250.0 * si::ampere * si::second,
                              .unreachedAgainCharge = 100.0 * si::ampere * si::second,
                              .provenCharge         = 0.0 * si::ampere * si::second,
                              .sensorTestFall       = celsius(6),
                              .sensorTestLimit      = std::chrono::milliseconds{2000},
                              .fastRiseWindow       = std::chrono::milliseconds{5000},
                              .fastMinRise          = celsius(15),
                              .riseChargeWindow     = 50.0 * si::ampere * si::second,
                              .minRisePerCharge     = mp_units::delta<si::degree_Celsius>(0.4)
                                                    / (si::ampere * si::second),
                              .heatGap              = std::chrono::milliseconds{50},
                              .stuckWindow          = std::chrono::milliseconds{500},
                              .jumpMax              = jumpMax,
                              .overRange            = overRange,
                              .overRangeResume      = overRangeResume};
/// Its temperatures are as read, about half the real ones (Tweezers::Scale). One C120 of tweezers (Tweezers.hpp): at most 2.5 of 11 half-cycles heated, one reading in 110 ms. Resistance and the
/// 13 A at which the ADC clips one polarity are measured, the times and rises come from the tip fitted to a recorded run to
/// 200 and 300 °C (2026-12-29, tests/tweezers_test.cpp). Its thermocouple is next to the heater: a healthy reading falls by
/// 10 °C within a second of the pause, one at a third of the gain does not - with the 2 s and 4 °C before, set on a guessed
/// tip, every hot tip passed, and that sensor heated its tip to 900 °C for ever. Now Er5 after ~17 s, the tip at ~800 °C; a
/// shorter Er5 trips on healthy tips in big joints. No rule on rise and heat tells a weak
/// sensor from a heavier tip or a joint: a burst of heat does, PulseResponse.hpp.
constexpr HeatRules c120Rules{.nominalPeak          = 13.0 * si::ampere,
                              .heatAllowance        = 0.9 * si::ampere,
                              .noRiseCharge         = 5.0 * si::ampere * si::second,
                              .noRiseAgainCharge    = 2.0 * si::ampere * si::second,
                              .unreachedCharge      = 20.0 * si::ampere * si::second,
                              .unreachedAgainCharge = 9.0 * si::ampere * si::second,
                              .provenCharge         = 10.0 * si::ampere * si::second,
                              .sensorTestFall       = celsius(10),
                              .sensorTestLimit      = std::chrono::milliseconds{1000},
                              .fastRiseWindow       = std::chrono::milliseconds{1500},
                              .fastMinRise          = celsius(15),
                              .riseChargeWindow     = 5.0 * si::ampere * si::second,
                              .minRisePerCharge     = mp_units::delta<si::degree_Celsius>(7.5)
                                                    / (si::ampere * si::second),
                              .heatGap              = std::chrono::milliseconds{110},
                              .stuckWindow          = std::chrono::milliseconds{1000},
                              .jumpMax              = celsius(250),
                              // as read: really 600 and 550 °C (Tweezers::Scale)
                              .overRange       = celsius(299),
                              .overRangeResume = celsius(274)};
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
