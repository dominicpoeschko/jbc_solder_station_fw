#pragma once
// The heater's plausibility checks on the tip reading and the heater current (Temp, src/Temperature.hpp): a reading
// that does not answer the heating is not the tip's, and a heater driven on it burns the tip and trips the fuse.
//
// No hardware in here (chrono and TimingConfig.hpp only): tests/tip_guard_test.cpp drives it with simulated readings.
// Temp feeds it from the ADC interrupt - powerUpdate() and conversion() at every tip conversion (every zero crossing),
// currentSample() at every current conversion (the peak of each half-cycle) - asks mayHeat() before every switch-on, and
// switches the heater off when a feed returns true.
//
// Two kinds of fault (CLAUDE.md "The safety latch"):
// - LATCHED until a power cycle - the reading or the front end is broken, and a retry would heat on it again:
//   - Er1 noRise: full power from a cold reading, and the reading does not rise fastMinRise within fastRiseWindow
//     (a dead sensor or front end, a reading at the zero rail, a shorted thermocouple);
//   - Er2 slowRise: the heat delivered (noRiseCharge over the idle allowance) has not made the averaged reading rise
//     riseMin above its lowest since it last rose or reached the setpoint - a stuck or dead sensor that reads hot, a
//     reading that falls; a big joint that slowly warms passes (dominic, 2026-11-07: "judge rise, not time");
//   - Er3 stuck: the heater on for a share of a stuckWindow and the raw conversion moves by no more than
//     stuckMaxSpanRaw (a frozen ADC or a front end at a rail - a live chain shows the ADC's own noise);
//   - Er5 fullPowerTooLong: unreachedCharge of heat without the averaged reading reaching the setpoint - a reading
//     that creeps up and never gets there (too little gain); Er2 and Er5 count heat, not time (TimingConfig.hpp);
//   - Er6 tooLittleRise: from a cold reading (riseChargeBelow), the charge the heater drew (peak current x time) against the rise the
//     reading shows - too little rise for the energy is a front end with too little gain;
//   - Er8 currentSense: the current sensor's zero, measured with the heater off at boot, is outside what the sensor
//     can give - every current check above would be blind;
//   - Er9 stuckOn: current above noCurrent in currentWhileOffHalfCycles unheated half-cycles in a row, or in that
//     many of one mains polarity's in a row - a heater that cannot be switched off (a shorted switch); Temp's safe
//     state opens the second switch (Tip1Sw). Per polarity too: a switch is two MOSFETs source to source, and ONE of
//     them shorted conducts in one polarity only (the other's body diode) - every other unheated half-cycle without
//     current, which ended the single run before it reached 2 (until 2026-11-07);
// - HELD while the cause is there, then clear by themselves (nothing heats meanwhile; the checks watch the next
//   heat-up from the start):
//   - Er4 overRange: the reading above overRange for overRangeConversions conversions in a row, the tip in the
//     handle; clears once the reading has been at or below overRangeResume without a break for overRangeRecoverHold;
//   - Er7 noCurrent: noCurrentHalfCycles heated half-cycles in a row draw less than noCurrent - no tip in the handle,
//     an open heater or a dead switch; one probe half-cycle every noCurrentProbePeriod, cleared by a probe that draws
//     current. Before the latched checks: a tip pulled without the remove signal must not end in Er1/Er3;
//   - Er10 jumping: two conversions in a row apart by more than jumpMax, jumpConversions times in a row, the tip in
//     the handle - the input is not on a thermocouple (a cartridge out of the handle: TC+ on the floating heater
//     winding, measured alternating 112/619 °C with the mains polarity); judged on each conversion, not on the
//     two-sample mean, which made that a steady 365 °C; clears after jumpRecoverHold without a jump.
// Thresholds: safetyConfig, TimingConfig.hpp, each with where its number comes from.
//
// Integers only (2026-11-07): the ADC interrupt runs this on a Cortex-M0+ without an FPU, where each float operation is
// a library call. Temperatures in 0.01 °C (TipReading::Centi), the current sensor's zero in 1/256 ADC counts, the
// heater current in mA, the charge it drew in mA x clock ticks (64 bits) - every threshold converted from safetyConfig
// at compile time, no division at run time but the zero's follow (a shift).
#include "TimingConfig.hpp"
#include "TipReading.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <mp-units/systems/si/constants.h>

/// What the tip guard holds the heater for; the display shows "Er" and the number, the remote the cause.
enum class TipFault : std::uint8_t {
    none             = 0,
    noRise           = 1,
    slowRise         = 2,
    stuck            = 3,
    overRange        = 4,
    fullPowerTooLong = 5,
    tooLittleRise    = 6,
    noCurrent        = 7,
    currentSense     = 8,
    stuckOn          = 9,
    jumping          = 10,
};

/// Er4, Er7 and Er10 clear by themselves once their cause is gone; every other fault holds until a power cycle.
constexpr bool latches(TipFault f) {
    return f != TipFault::none && f != TipFault::overRange && f != TipFault::noCurrent
        && f != TipFault::jumping;
}

template<typename TimePoint>
struct TipGuard {
    // the units (kvasir_work rule: every quantity has its unit in its type), all with integer reps
    using Centi    = TipReading::Centi;
    using Duration = typename TimePoint::duration;
    using Period   = typename Duration::period;
    /// One count of the clock: the charge's time unit, so a half-cycle's time needs no conversion.
    static constexpr auto tick
      = mp_units::mag_ratio<Period::num, Period::den> * mp_units::si::second;
    static constexpr auto milliAmps = mp_units::si::milli<mp_units::si::ampere>;
    using MilliAmps                 = mp_units::quantity<milliAmps, std::int32_t>;
    using Charge                    = mp_units::quantity<milliAmps * tick, std::int64_t>;

private:
    /// safetyConfig in the guard's integers, converted at compile time.
    static constexpr Centi     fastCheckBelow{safetyConfig::fastCheckBelow};
    static constexpr Centi     fastMinRise{safetyConfig::fastMinRise};
    static constexpr Centi     riseMin{safetyConfig::riseMin};
    static constexpr Centi     reachedWithin{safetyConfig::reachedWithin};
    static constexpr Centi     jumpMax{safetyConfig::jumpMax};
    static constexpr Centi     overRange{safetyConfig::overRange};
    static constexpr Centi     overRangeResume{safetyConfig::overRangeResume};
    static constexpr Centi     riseChargeBelow{safetyConfig::riseChargeBelow};
    static constexpr MilliAmps noCurrent{
      mp_units::value_cast<std::int32_t>(safetyConfig::noCurrent.in(milliAmps))};
    static constexpr Charge riseChargeWindow{
      mp_units::value_cast<std::int64_t>(safetyConfig::riseChargeWindow.in(milliAmps * tick))};
    static constexpr MilliAmps nominalPeak{
      mp_units::value_cast<std::int32_t>(safetyConfig::nominalPeak.in(milliAmps))};
    static constexpr MilliAmps heatAllowance{
      mp_units::value_cast<std::int32_t>(safetyConfig::heatAllowance.in(milliAmps))};
    static constexpr Charge noRiseCharge{
      mp_units::value_cast<std::int64_t>(safetyConfig::noRiseCharge.in(milliAmps * tick))};
    static constexpr Charge unreachedCharge{
      mp_units::value_cast<std::int64_t>(safetyConfig::unreachedCharge.in(milliAmps * tick))};
    static_assert(heatAllowance < nominalPeak,
                  "full power must owe heat");
    /// Er6's limit the other way round, the charge one 0.01 °C of rise may cost (8.4 °C per A s: 5.7e7 mA ticks of
    /// the 48 MHz clock): rise x it < the charge drawn is too little rise - a multiply, no division.
    static constexpr auto chargePerRise = mp_units::value_cast<std::int64_t>(
      (1.0 / safetyConfig::minRisePerCharge).in(milliAmps * tick / TipReading::centiDegC));
    static_assert(chargePerRise.numerical_value_in(chargePerRise.unit) > 100,
                  "Er6's limit needs its digits");

    static constexpr double rawPerAmp
      = safetyConfig::currentRawPerAmp.numerical_value_in(mp_units::one / mp_units::si::ampere);
    /// The current sensor's offsets are kept in 1/256 ADC counts (the zero follows its drift in steps below one).
    static constexpr std::int32_t zeroScale = 256;

    /// A non-negative constant to the nearest integer, a tie up.
    static consteval std::int64_t nearest(double v) {
        constexpr double half{0.5};
        auto const       whole = static_cast<std::int64_t>(v);
        return v - static_cast<double>(whole) >= half ? whole + 1 : whole;
    }

    /// noCurrent as an offset from the zero, in 1/256 counts.
    static constexpr auto noCurrentScaled = static_cast<std::int32_t>(nearest(
      safetyConfig::noCurrent.numerical_value_in(mp_units::si::ampere) * rawPerAmp * zeroScale));
    /// mA per ADC count, Q16: an offset of whole counts (<= 65535) times it fits 32 bits.
    static constexpr auto milliAmpsPerCountQ16
      = static_cast<std::uint32_t>(nearest(65536.0 * 1000.0 / rawPerAmp));
    static_assert(0xFFFFULL * milliAmpsPerCountQ16 <= 0xFFFF'FFFFULL,
                  "a 16-bit offset times it fits 32 bits");
    static constexpr Duration maxHalfCycle{safetyConfig::maxHalfCycle};
    static constexpr Charge   unconfirmedCharge{
      mp_units::value_cast<std::int64_t>(safetyConfig::unconfirmedCharge.in(milliAmps * tick))};
    static_assert(unconfirmedCharge <= noRiseCharge && unconfirmedCharge <= unreachedCharge);
    /// Er2's runaway in integers: the current I may fall to keep x I_ref x (K + T_ref) / (K + T), K = 1 / alpha - 20 °C
    /// in 0.01 °C (the PTC R = R20 (1 + alpha (T - 20))), multiplied out - 32-bit products, no division.
    static constexpr std::int32_t runawayK
      = static_cast<std::int32_t>(nearest(100.0 * (1.0 / safetyConfig::runawayAllowAlpha - 20.0)));
    static constexpr std::uint32_t runawayKeepQ10 = static_cast<std::uint32_t>(
      nearest(1024.0 * static_cast<double>(safetyConfig::runawayKeepPercent) / 100.0));
    static constexpr std::uint32_t heatingUpQ10 = static_cast<std::uint32_t>(
      nearest(1024.0 * static_cast<double>(safetyConfig::heatingUpPercent) / 100.0));
    static constexpr std::uint32_t ptcKeepQ10 = static_cast<std::uint32_t>(
      nearest(1024.0 * static_cast<double>(100U - safetyConfig::ptcConfirmFallPercent) / 100.0));
    static constexpr Centi ptcConfirmRise{safetyConfig::ptcConfirmRise};
    static_assert(13'600ULL * (14'667ULL + 73'100ULL) < (1ULL << 31U),
                  "a peak current (mA) times K + a reading (0.01 °C) fits 31 bits");

    /// `current` for `d`: the charge of a half-cycle (a multiply).
    static constexpr Charge chargeOf(MilliAmps current,
                                     Duration  d) {
        return current * mp_units::quantity<tick, std::int64_t>{d.count(), tick};
    }

    /// An offset from the zero (1/256 counts) as the current it means.
    static constexpr MilliAmps currentOf(std::int32_t offScaled) {
        auto const counts
          = static_cast<std::uint32_t>(offScaled < 0 ? -offScaled : offScaled) / zeroScale;
        return MilliAmps{static_cast<std::int32_t>((counts * milliAmpsPerCountQ16) >> 16U),
                         milliAmps};
    }

    /// The same with the sensor's sign: above its zero positive.
    static constexpr MilliAmps signedCurrentOf(std::int32_t offScaled) {
        return offScaled < 0 ? -currentOf(offScaled) : currentOf(offScaled);
    }

    /// An unheated half-cycle's sample into its polarity's OffCurrent (stops at 0xFFFF samples: nobody took it for
    /// ~20 min, and the sum stays within 32 bits at the sensor's 20 A).
    void noteOff(bool         positive,
                 std::int32_t offScaled) {
        auto& o = offCurrent_[positive ? 0U : 1U];
        if(o.samples == 0xFFFFU) { return; }
        auto const a    = signedCurrentOf(offScaled);
        auto const away = [](MilliAmps x) { return x < MilliAmps{} ? -x : x; };
        ++o.samples;
        o.sum += a;
        if(away(a) > away(o.extreme)) { o.extreme = a; }
    }

public:
    /// The current at the peak of one mains polarity's unheated half-cycles since the last takeOffCurrent() (only
    /// once the zero is measured): what a switch that does not open lets through, and in which polarity.
    struct OffCurrent {
        std::uint16_t samples;
        MilliAmps     sum;       ///< signed: the sensor's sign
        MilliAmps     extreme;   ///< the sample furthest from 0, its sign kept
    };

    /// What Er9 tripped on: the sample that tripped it, and each polarity's run of unheated half-cycles with current.
    struct StuckSwitch {
        MilliAmps     current;   ///< signed
        bool          positive;
        std::uint32_t runPositive;
        std::uint32_t runNegative;
    };

    /// What holds the heater now (none: nothing). Written from the ADC interrupt only.
    [[nodiscard]] TipFault fault() const { return fault_.load(std::memory_order_relaxed); }

    /// A latched fault: off until a power cycle.
    [[nodiscard]] bool latched() const { return latches(fault()); }

    /// Before every switch-on. False: the heater stays off - a fault, the current sensor's zero not measured yet
    /// (the first currentZeroSamples half-cycles after the boot), or, while noCurrent holds, all but one probe
    /// half-cycle every noCurrentProbePeriod.
    bool mayHeat(TimePoint now) {
        auto const f = fault();
        if(f == TipFault::noCurrent) {
            if(now - heldSince_ < safetyConfig::noCurrentProbePeriod) { return false; }
            heldSince_ = now;
            probing_   = true;
            return true;
        }
        return f == TipFault::none && zeroSamples_ >= safetyConfig::currentZeroSamples;
    }

    /// Every tip conversion: Er1, the cold reading's rule. `full`: the PID asks for (nearly) full power and the
    /// transformer limit does not hold it off (a heater held off does not warm the tip either). True: switch the
    /// heater off now.
    bool powerUpdate(TimePoint now,
                     Centi     tempC,
                     bool      full) {
        if(fault() != TipFault::none || !full) {
            fullPower_ = false;
            return false;
        }
        if(!fullPower_) {
            fullPower_ = true;
            anchor(now, tempC);
            return false;
        }
        // a reading that falls cold in the stretch (a sensor failing low in use: the first mean after the drop is
        // still half the old reading) gets the fast rule from here; a hot one is Er2 / Er5's (heat, not time)
        if(!fastWindow_) {
            if(tempC < fastCheckBelow) { anchor(now, tempC); }
            return false;
        }
        if(now - windowSince_ < safetyConfig::fastRiseWindow) { return false; }
        if(tempC - fromC_ < fastMinRise) { return trip(TipFault::noRise); }
        anchor(now, tempC);
        return false;
    }

    /// Every tip conversion. `raw`: the ADC result (16 samples summed), `sampleC`: this conversion alone,
    /// `tempC`: the reading the PID gets (the mean of this conversion and the one before), `setpointC`: what the loop
    /// regulates to now, `heating`: the heater is on for the half-cycle this conversion starts, `tipRemoved`: the
    /// handle's remove signal. True: switch the heater off now.
    bool conversion(TimePoint     now,
                    std::uint16_t raw,
                    Centi         sampleC,
                    Centi         tempC,
                    Centi         setpointC,
                    bool          heating,
                    bool          tipRemoved) {
        lastTempC_ = tempC;
        // Er10: against the conversion before - the mean of the two hides a reading that jumps between them
        bool const jump = haveSample_ && TipReading::distance(sampleC, lastSampleC_) > jumpMax;
        lastSampleC_    = sampleC;
        haveSample_     = true;
        auto const f    = fault();
        if(latches(f)) { return false; }

        if(f == TipFault::jumping) {
            // back once no conversion has jumped for the hold time; every jump starts it again
            if(jump) {
                plausible_ = false;
            } else if(!plausible_) {
                plausible_      = true;
                plausibleSince_ = now;
            } else if(now - plausibleSince_ >= safetyConfig::jumpRecoverHold) {
                recover();
            }
            return false;
        }

        if(f == TipFault::overRange) {
            // back once the reading has been plausible without a break for the hold time (a flickering contact
            // starts the hold again at every implausible conversion)
            if(tempC > overRangeResume) {
                plausible_ = false;
            } else if(!plausible_) {
                plausible_      = true;
                plausibleSince_ = now;
            } else if(now - plausibleSince_ >= safetyConfig::overRangeRecoverHold) {
                recover();
            }
            return false;
        }

        if(tipRemoved) { ptcSeen_ = false; }   // another cartridge may come: its PTC is seen again
        // an open thermocouple at the top rail; with the tip out of the handle anything may come
        if(!tipRemoved && tempC > overRange) {
            if(++overRangeRun_ >= safetyConfig::overRangeConversions) {
                return hold(TipFault::overRange, now);
            }
        } else {
            overRangeRun_ = 0;
        }
        // a reading that is no temperature (the input not on a thermocouple); with the tip out anything may come
        if(!tipRemoved && jump) {
            if(++jumpRun_ >= safetyConfig::jumpConversions) { return hold(TipFault::jumping, now); }
        } else {
            jumpRun_ = 0;
        }
        if(f != TipFault::none) { return false; }   // noCurrent: no heating to judge the reading by

        answeredHeat(now, tempC, setpointC);

        if(blockCount_ == 0) {
            blockSince_ = now;
            rawMin_     = raw;
            rawMax_     = raw;
        }
        rawMin_ = std::min(rawMin_, raw);
        rawMax_ = std::max(rawMax_, raw);
        ++blockCount_;
        if(heating) { ++blockHeated_; }
        if(now - blockSince_ < safetyConfig::stuckWindow) { return false; }

        bool const heated = blockHeated_ * safetyConfig::stuckMinHeatedDen
                         >= blockCount_ * safetyConfig::stuckMinHeatedNum;
        bool const flat
          = static_cast<std::uint32_t>(rawMax_ - rawMin_) <= safetyConfig::stuckMaxSpanRaw;
        blockCount_  = 0;
        blockHeated_ = 0;
        if(heated && flat) { return trip(TipFault::stuck); }
        return false;
    }

    /// Every current conversion (at the half-cycle's peak). `raw`: the ADC result (16 samples summed), `heated`: the
    /// heater is on in this half-cycle, `positive`: its mains polarity (ZCD::edge). True: switch the heater off now.
    bool currentSample(TimePoint     now,
                       std::uint16_t raw,
                       bool          heated,
                       bool          positive) {
        auto const f     = fault();
        auto const value = static_cast<std::int32_t>(raw) * zeroScale;
        if(latches(f)) {
            // still counted for the metrics: after Er9 the off current shows whether the second switch holds
            if(!heated && zeroSamples_ >= safetyConfig::currentZeroSamples) {
                noteOff(positive, value - zero_);
            }
            return false;
        }

        if(!heated) {
            charging_ = false;
            if(zeroSamples_ < safetyConfig::currentZeroSamples) {
                // the median, not the mean: one disturbed sample would move a mean of 8 by an eighth of its error
                // (a 5 A spike: 0.6 A, more than noCurrent - Er9 on every unheated half-cycle after it); a
                // stuck switch's +-I alternates, four each way, and its median is the zero again
                zeroRaw_[zeroSamples_] = raw;
                ++zeroSamples_;
                if(zeroSamples_ < safetyConfig::currentZeroSamples) { return false; }
                // insertion sort: 8 values; std::ranges::sort's introsort cost 2.5 KB of flash (clang release)
                for(std::size_t i = 1; i < zeroRaw_.size(); ++i) {
                    auto const  v = zeroRaw_[i];
                    std::size_t j = i;
                    for(; j > 0 && zeroRaw_[j - 1] > v; --j) { zeroRaw_[j] = zeroRaw_[j - 1]; }
                    zeroRaw_[j] = v;
                }
                zero_ = (static_cast<std::int32_t>(zeroRaw_[(zeroRaw_.size() / 2) - 1])
                         + static_cast<std::int32_t>(zeroRaw_[zeroRaw_.size() / 2]))
                      * (zeroScale / 2);
                if(zero_ < static_cast<std::int32_t>(safetyConfig::currentZeroMinRaw) * zeroScale
                   || zero_
                        > static_cast<std::int32_t>(safetyConfig::currentZeroMaxRaw) * zeroScale)
                {
                    return trip(TipFault::currentSense);
                }
                return false;
            }
            // the zero follows its drift on the half-cycles without heat; a current there is not followed - in
            // currentWhileOffHalfCycles of them in a row, or of one polarity's in a row, it is a switch that does not
            // open. A half-cycle without current ends the run and its own polarity's only: one shorted MOSFET of a
            // switch conducts in one polarity, and the other's empty half-cycles come in between
            auto const off = value - zero_;
            noteOff(positive, off);
            auto& run = offRun_[positive ? 0U : 1U];
            if(off < noCurrentScaled && -off < noCurrentScaled) {
                run     = 0;
                anyRun_ = 0;
                zero_ += off / static_cast<std::int32_t>(safetyConfig::currentZeroFollowDiv);
                return false;
            }
            ++currentWhileOff_;
            if(++run >= safetyConfig::currentWhileOffHalfCycles
               || ++anyRun_ >= safetyConfig::currentWhileOffHalfCycles)
            {
                stuck_ = StuckSwitch{.current     = signedCurrentOf(off),
                                     .positive    = positive,
                                     .runPositive = offRun_[0],
                                     .runNegative = offRun_[1]};
                return trip(TipFault::stuckOn);
            }
            return false;
        }
        // a heated half-cycle ends every run: the next (other polarity's) sample may still read its current
        // (TimingConfig.hpp currentWhileOffHalfCycles)
        offRun_ = {};
        anyRun_ = 0;

        auto const amps    = currentOf(value - zero_);
        lastHeatedCurrent_ = amps;
        if(f == TipFault::noCurrent) {
            if(probing_) {
                probing_ = false;
                if(amps >= noCurrent) { recover(); }
            }
            return false;
        }
        if(f != TipFault::none) { return false; }

        if(amps < noCurrent) {
            charging_ = false;
            if(++noCurrentRun_ >= safetyConfig::noCurrentHalfCycles) {
                return hold(TipFault::noCurrent, now);
            }
            return false;
        }
        noCurrentRun_ = 0;

        if(runaway(amps)) { return trip(TipFault::slowRise); }

        // Er2 / Er5: the heat, at least at nominalPeak - a current sensor that reads low does not stretch the bounds;
        // until the PTC is seen, the short budget (TimingConfig.hpp)
        auto const counted
          = chargeOf(std::max(amps, nominalPeak), std::min(now - heatAt_, maxHalfCycle));
        heatAt_ = now;
        noRiseOwed_ += counted;
        unreachedOwed_ += counted;
        bool const leaving
          = ptcSeen_ && !heatingUp_;   // the current shows the heat leaving: the long budgets
        if(noRiseOwed_ >= (leaving ? noRiseCharge : unconfirmedCharge)) {
            return trip(TipFault::slowRise);
        }
        if(unreachedOwed_ >= (leaving ? unreachedCharge : unconfirmedCharge)) {
            return trip(TipFault::fullPowerTooLong);
        }

        // Er6: the charge drawn from a cold reading against the rise, over riseChargeWindowAs
        if(!charging_) {
            if(lastTempC_ < riseChargeBelow) {
                charging_    = true;
                charge_      = Charge{};
                chargeFromC_ = lastTempC_;
                chargedAt_   = now;
            }
            return false;
        }
        auto const dt = std::min(now - chargedAt_, maxHalfCycle);
        chargedAt_    = now;
        charge_ += amps * mp_units::quantity<tick, std::int64_t>{dt.count(), tick};
        if(charge_ < riseChargeWindow) { return false; }
        charging_
          = false;   // judged; a new window only while the reading is still below riseChargeBelow
        if((lastTempC_ - chargeFromC_) * chargePerRise < charge_) {
            return trip(TipFault::tooLittleRise);
        }
        return false;
    }

    /// Unheated half-cycles whose current was not the zero's (Er9 after currentWhileOffHalfCycles in a row, or of one
    /// polarity in a row).
    [[nodiscard]] std::uint32_t currentWhileOff() const { return currentWhileOff_; }

    /// What Er9 tripped on (all 0 before it did); read after fault() says stuckOn - nothing writes it then.
    [[nodiscard]] StuckSwitch stuckSwitch() const { return stuck_; }

    /// The unheated half-cycles' current per polarity ([0] positive, [1] negative) since the last call; Temp takes it
    /// inside its critical section (the ADC interrupt writes it).
    std::array<OffCurrent,
               2>
    takeOffCurrent() {
        auto const r = offCurrent_;
        offCurrent_  = {};
        return r;
    }

    // -- for the 1 Hz metrics (Temp::takeHeaterReport) ----------------------------------------------------------------
    /// The peak current of the last heated half-cycle.
    [[nodiscard]] MilliAmps lastHeatedCurrent() const { return lastHeatedCurrent_; }

    /// The current sensor's zero, ADC counts (0 until measured).
    [[nodiscard]] std::int32_t currentZero() const { return zero_ / zeroScale; }

    /// Er2's heat owed a rise of riseMin, Er5's owed the setpoint (TimingConfig.hpp noRiseCharge, unreachedCharge).
    [[nodiscard]] Charge noRiseOwed() const { return noRiseOwed_; }

    [[nodiscard]] Charge unreachedOwed() const { return unreachedOwed_; }

    /// The heater's PTC seen (the current trusted, the long Er2 / Er5 budgets).
    [[nodiscard]] bool ptcSeen() const { return ptcSeen_; }

    /// How far the averaged reading stands above its lowest since the heat began (Er2 wants riseMin).
    [[nodiscard]] Centi riseSeen() const {
        return haveMean_
               ? TipReading::centi(riseMeanQ_ >> safetyConfig::riseAverageShift) - riseLow_
               : Centi{};
    }

private:
    /// Er2 / Er5's reading side, every conversion without a fault: the allowance drains the heat owed, the mean
    /// follows the reading, and a rise of riseMin above the lowest mean since the heat began - or the setpoint reached -
    /// is the answer the heat was owed (TimingConfig.hpp).
    void answeredHeat(TimePoint now,
                      Centi     tempC,
                      Centi     setpointC) {
        auto const drain = chargeOf(heatAllowance, std::min(now - conversionAt_, maxHalfCycle));
        conversionAt_    = now;
        noRiseOwed_      = std::max(noRiseOwed_ - drain, Charge{});
        unreachedOwed_   = std::max(unreachedOwed_ - drain, Charge{});

        auto const c = TipReading::count(tempC);
        riseMeanQ_   = haveMean_ ? riseMeanQ_ + c - (riseMeanQ_ >> safetyConfig::riseAverageShift)
                                 : c * (std::int32_t{1} << safetyConfig::riseAverageShift);
        haveMean_    = true;
        auto const mean = TipReading::centi(riseMeanQ_ >> safetyConfig::riseAverageShift);

        if(mean + reachedWithin >= setpointC) {
            noRiseOwed_    = Charge{};
            unreachedOwed_ = Charge{};
            riseLow_       = mean;
        } else if(noRiseOwed_ == Charge{} || mean < riseLow_) {
            riseLow_
              = mean;   // nothing owed yet (idle, cooling): the reference follows; or a new low
        } else if(mean - riseLow_ >= riseMin) {
            noRiseOwed_ = Charge{};   // it rose: the heat was answered, a new reference
            riseLow_    = mean;
        }
    }

    /// Er2's runaway and the PTC's confirmation, at every heated current sample without a fault (TimingConfig.hpp): the
    /// stretch's reference current (the mean of its first runawayRefHalfCycles) and reading, the current's mean since.
    bool runaway(MilliAmps amps) {
        auto const a = static_cast<std::uint32_t>(
          std::max(amps.numerical_value_in(milliAmps), std::int32_t{0}));
        heatingUp_ = false;
        if(!fullPower_) {
            refN_     = 0;   // the next stretch takes its own reference
            refHot_   = false;
            ptcArmed_ = false;
            return false;
        }
        auto const mean = riseMeanQ_ >> safetyConfig::riseAverageShift;   // 0.01 °C
        // the reference after the stretch's first runawaySettleHalfCycles: from idle to full power the heater runs ahead
        // of the copper (and of a sensor at the tip) by its lead, its current falls by that much - the heat leaving
        // is what is judged, not the lead
        constexpr auto settle = safetyConfig::runawaySettleHalfCycles;
        if(refN_ < settle + safetyConfig::runawayRefHalfCycles) {
            if(refN_ == 0
               && !ptcArmed_) {   // the PTC from the stretch's very start: the coldest heater
                ptcFromC_ = mean;
                ptcFromA_ = a;
                ptcArmed_ = !refHot_;
            }
            if(refN_ == settle) {
                refSum_ = 0;
                refC_   = mean;
            }
            if(refN_ >= settle) { refSum_ += a; }
            if(++refN_ < settle + safetyConfig::runawayRefHalfCycles) { return false; }
            refA_   = refSum_ / safetyConfig::runawayRefHalfCycles;   // a power of two: a shift
            avgAQ3_ = refA_ << 3U;
            refHot_ = refC_ >= TipReading::count(fastCheckBelow);
            return false;
        }
        avgAQ3_ += a;
        avgAQ3_ -= avgAQ3_ >> 3U;   // the mean of ~8 heated half-cycles
        auto const avg = avgAQ3_ >> 3U;
        if(ptcArmed_ && mean - ptcFromC_ >= TipReading::count(ptcConfirmRise)) {
            ptcArmed_ = false;
            if(avg <= ((ptcFromA_ * ptcKeepQ10) >> 10U)) { ptcSeen_ = true; }
        }
        if(!refHot_) {
            // a cold start: Er1 and Er6 judge it; the runaway takes its reference once the reading is hot
            if(mean >= TipReading::count(fastCheckBelow)) {
                refN_   = 0;
                refHot_ = true;
            }
            return false;
        }
        auto const ref
          = (refA_ * static_cast<std::uint32_t>(std::max(runawayK + refC_, std::int32_t{1})))
         >> 10U;
        // a reading below its reference asks for no more current than the reference (a PTC heater that cooled would
        // draw more, but how much is alpha's and the mains' - Er1 judges a reading that falls cold)
        auto const now = avg * static_cast<std::uint32_t>(runawayK + std::max(mean, refC_));
        heatingUp_     = now < ref * heatingUpQ10;
        return now < ref * runawayKeepQ10;
    }

    void anchor(TimePoint now,
                Centi     tempC) {
        windowSince_ = now;
        fromC_       = tempC;
        fastWindow_  = tempC < fastCheckBelow;
    }

    /// Every window starts again: the next heat-up is watched from its beginning.
    void restartWindows() {
        fullPower_     = false;
        refN_          = 0;
        refHot_        = false;
        ptcArmed_      = false;
        noRiseOwed_    = Charge{};
        unreachedOwed_ = Charge{};
        haveMean_      = false;
        blockCount_    = 0;
        blockHeated_   = 0;
        overRangeRun_  = 0;
        jumpRun_       = 0;
        noCurrentRun_  = 0;
        charging_      = false;
        plausible_     = false;
        probing_       = false;
    }

    /// The windows restart at recover(): a latched fault never needs them again.
    bool trip(TipFault why) {
        fault_.store(why, std::memory_order_relaxed);
        return true;
    }

    bool hold(TipFault  why,
              TimePoint now) {
        if(why == TipFault::noCurrent || why == TipFault::jumping) {
            ptcSeen_ = false;   // the cartridge out, maybe another one back: its PTC is seen again
        }
        heldSince_ = now;
        return trip(why);
    }

    void recover() {
        restartWindows();
        fault_.store(TipFault::none, std::memory_order_relaxed);
    }

    std::atomic<TipFault> fault_{TipFault::none};

    bool      fullPower_{false};
    bool      fastWindow_{false};
    TimePoint windowSince_{};

    // Er2 / Er5: the heat owed an answer (mA x ticks), the reading's mean (0.01 °C << riseAverageShift) and its lowest
    Charge       noRiseOwed_{};
    Charge       unreachedOwed_{};
    std::int32_t riseMeanQ_{};
    bool         haveMean_{false};
    Centi        riseLow_{};
    TimePoint    conversionAt_{};
    TimePoint    heatAt_{};
    MilliAmps    lastHeatedCurrent_{};

    // Er2's runaway (mA as plain counts in its products: runaway()) and the PTC seen
    std::uint32_t refN_{};
    std::uint32_t refSum_{};
    std::uint32_t refA_{};
    std::uint32_t avgAQ3_{};
    std::int32_t  refC_{};   // 0.01 °C
    bool          refHot_{false};
    bool          ptcArmed_{false};
    std::int32_t  ptcFromC_{};
    std::uint32_t ptcFromA_{};
    bool          ptcSeen_{false};
    bool  heatingUp_{false};   // the current fell to heatingUpPercent of what the reading explains
    Centi fromC_{};
    Centi lastTempC_{};

    std::uint32_t overRangeRun_{};
    std::uint32_t jumpRun_{};
    Centi         lastSampleC_{};
    bool          haveSample_{false};
    bool          plausible_{false};   // Er4 / Er10: the reading plausible since plausibleSince_
    TimePoint     plausibleSince_{};

    TimePoint     blockSince_{};
    std::uint16_t rawMin_{};
    std::uint16_t rawMax_{};
    std::uint32_t blockCount_{};
    std::uint32_t blockHeated_{};

    std::int32_t                                                zero_{};   // 1/256 counts
    std::array<std::uint16_t, safetyConfig::currentZeroSamples> zeroRaw_{};
    std::uint32_t                                               zeroSamples_{};
    std::uint32_t                                               noCurrentRun_{};
    std::uint32_t                                               currentWhileOff_{};
    std::array<std::uint32_t, 2> offRun_{};   // [0] positive, [1] negative
    std::uint32_t                anyRun_{};   // either polarity
    std::array<OffCurrent, 2>    offCurrent_{};
    StuckSwitch                  stuck_{};
    TimePoint                    heldSince_{};
    bool                         probing_{false};

    bool      charging_{false};
    Charge    charge_{};
    Centi     chargeFromC_{};
    TimePoint chargedAt_{};
};
