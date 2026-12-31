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
//     (a dead sensor or front end, a reading at the zero rail, a shorted thermocouple), and the sensor test failed;
//   - Er2 slowRise: the heat delivered (noRiseCharge over the idle allowance) has not made the averaged reading rise
//     riseMin above its lowest since it last rose or reached the setpoint, and the sensor test failed - a stuck or
//     dead sensor that reads hot, a reading that creeps or falls;
//   - Er3 stuck: the heater on for a share of a stuckWindow and the raw conversion moves by no more than
//     stuckMaxSpanRaw (a frozen ADC or a front end at a rail - a live chain shows the ADC's own noise);
//   - Er5 fullPowerTooLong: unreachedCharge of heat without the averaged reading reaching the setpoint, and the sensor
//     test failed - a reading that rises and never gets there (too little gain);
//   - Er6 tooLittleRise: from a cold reading (riseChargeBelow), too little rise for the charge the heater drew (peak
//     current x time), and the sensor test failed - a front end with too little gain. Tweezers also: a burst of heat hardly moves an arm's reading
//     (PulseResponse.hpp), at any temperature;
//   - the sensor test (Er1, Er2, Er5, Er6): the heater pauses, at most sensorTestLimit. In a joint the reading falls at once -
//     the sensor lives and the heat went into the joint: on with the heat, the sums start again;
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
//     two-sample mean, which made that a steady 365 °C; clears after jumpRecoverHold without a jump;
//   - Er11 secondTool: a cartridge in another connector (SecondTool.hpp, others()) - it would be heated too; clears once
//     every look for secondToolRecoverHold saw none.
// Thresholds: safetyConfig, TimingConfig.hpp, each with where its number comes from.
//
// Integers only (2026-11-07): the ADC interrupt runs this on a Cortex-M0+ without an FPU, where each float operation is
// a library call. Temperatures in 0.01 °C (TipReading::Centi), the current sensor's zero in 1/256 ADC counts, the
// heater current in mA, the charge it drew in mA x clock ticks (64 bits) - every threshold converted from safetyConfig
// at compile time, no division at run time but the zero's follow (a shift).
#include "Cartridge.hpp"
#include "HeatFrame.hpp"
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
    secondTool       = 11,
};

/// Er4, Er7, Er10 and Er11 clear by themselves once their cause is gone; every other fault holds until a power cycle.
constexpr bool latches(TipFault f) {
    return f != TipFault::none && f != TipFault::overRange && f != TipFault::noCurrent
        && f != TipFault::jumping && f != TipFault::secondTool;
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
    static constexpr Centi     riseMin{safetyConfig::riseMin};
    static constexpr Centi     reachedWithin{safetyConfig::reachedWithin};
    static constexpr Centi     riseChargeBelow{safetyConfig::riseChargeBelow};
    static constexpr MilliAmps noCurrent{
      mp_units::value_cast<std::int32_t>(safetyConfig::noCurrent.in(milliAmps))};
    /// safetyConfig::HeatRules in the guard's integers. Er6's limit the other way round, the charge one 0.01 °C of rise may
    /// cost (3 °C per A s: 1.6e8 mA ticks of the 48 MHz clock): rise x it < the charge drawn is too little rise - a
    /// multiply, no division.
    using ChargePerRise
      = mp_units::quantity<milliAmps * tick / TipReading::centiDegC, std::int64_t>;

    struct Limits {
        MilliAmps     nominalPeak;
        MilliAmps     heatAllowance;
        Charge        noRiseCharge;
        Charge        noRiseAgainCharge;
        Charge        unreachedCharge;
        Charge        unreachedAgainCharge;
        Charge        provenCharge;
        Centi         sensorTestFall;
        Duration      sensorTestLimit;
        Duration      fastRiseWindow;
        Centi         fastMinRise;
        Charge        riseChargeWindow;
        ChargePerRise chargePerRise;
        Duration      heatGap;
        Duration      stuckWindow;
        Centi         jumpMax;
        Centi         overRange;
        Centi         overRangeResume;
    };

    static consteval Limits limitsOf(safetyConfig::HeatRules const& r) {
        auto const amps
          = [](auto q) { return mp_units::value_cast<std::int32_t>(q.in(milliAmps)); };
        auto const charge
          = [](auto q) { return mp_units::value_cast<std::int64_t>(q.in(milliAmps * tick)); };
        return Limits{.nominalPeak          = amps(r.nominalPeak),
                      .heatAllowance        = amps(r.heatAllowance),
                      .noRiseCharge         = charge(r.noRiseCharge),
                      .noRiseAgainCharge    = charge(r.noRiseAgainCharge),
                      .unreachedCharge      = charge(r.unreachedCharge),
                      .unreachedAgainCharge = charge(r.unreachedAgainCharge),
                      .provenCharge         = charge(r.provenCharge),
                      .sensorTestFall       = Centi{r.sensorTestFall},
                      .sensorTestLimit      = r.sensorTestLimit,
                      .fastRiseWindow       = r.fastRiseWindow,
                      .fastMinRise          = Centi{r.fastMinRise},
                      .riseChargeWindow     = charge(r.riseChargeWindow),
                      .chargePerRise        = mp_units::value_cast<std::int64_t>(
                        (1.0 / r.minRisePerCharge).in(milliAmps * tick / TipReading::centiDegC)),
                      .heatGap         = r.heatGap,
                      .stuckWindow     = r.stuckWindow,
                      .jumpMax         = Centi{r.jumpMax},
                      .overRange       = Centi{r.overRange},
                      .overRangeResume = Centi{r.overRangeResume}};
    }

    /// Full power owes heat, Er2 asks before Er5, and Er6's limit has its digits.
    static consteval bool sound(Limits const& l) {
        return l.heatAllowance < l.nominalPeak && l.noRiseCharge < l.unreachedCharge
            && l.chargePerRise.numerical_value_in(l.chargePerRise.unit) > 100;
    }

    static constexpr Limits c245Limits = limitsOf(safetyConfig::c245Rules);
    static constexpr Limits c470Limits = limitsOf(safetyConfig::c470Rules);
    static constexpr Limits c120Limits = limitsOf(safetyConfig::c120Rules);
    static_assert(sound(c245Limits) && sound(c470Limits) && sound(c120Limits));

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
    /// A reading counts once a frame; twice that is a gap.
    static constexpr Duration maxReadingGap{2 * maxHalfCycle * HeatFrame::length};
    /// From one heated half-cycle to the next: 3 of a frame's 7 heated in a block leave this much, a third of the full power.
    static_assert(c245Limits.heatGap == (HeatFrame::length - 2) * maxHalfCycle
                  && c470Limits.heatGap == c245Limits.heatGap);
    /// Half-cycles from a look's first crossing to its last reading (SecondTool.hpp).
    static constexpr std::uint32_t lookLasts{4};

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

    /// A held fault (Er4, Er10) whose reading is plausible again: it ends with its hold time.
    [[nodiscard]] bool steadyAgain() const { return fault() != TipFault::none && plausible_; }

    /// A latched fault: off until a power cycle.
    [[nodiscard]] bool latched() const { return latches(fault()); }

    /// Another cartridge: its rules, the watch starts again. From the ADC interrupt.
    void cartridge(Cartridge::Type t) {
        limits_ = t == Cartridge::Type::c470 ? &c470Limits
                : t == Cartridge::Type::c120 ? &c120Limits
                                             : &c245Limits;
        overRange(limits_ == &c120Limits);
        restartWindows();
        proven_   = Charge{};
        haveMean_ = false;
    }

    /// Er4's limit alone: a C120's readings are about half its temperature (Tweezers::Scale), `c120`; any other's are its temperature.
    void overRange(bool c120) {
        auto const& l    = c120 ? c120Limits : c245Limits;
        overRange_       = l.overRange;
        overRangeResume_ = l.overRangeResume;
    }

    /// Before every switch-on. False: the heater stays off - a fault, the current sensor's zero not measured yet
    /// (the first currentZeroSamples half-cycles after the boot), the sensor test's pause, or, while noCurrent holds, all but one probe
    /// half-cycle every noCurrentProbePeriod.
    bool mayHeat(TimePoint now) {
        auto const f = fault();
        if(f == TipFault::noCurrent) {
            if(now - heldSince_ < safetyConfig::noCurrentProbePeriod) { return false; }
            heldSince_ = now;
            probing_   = true;
            return true;
        }
        return f == TipFault::none && !testing()
            && zeroSamples_ >= safetyConfig::currentZeroSamples;
    }

    /// Every tip conversion: Er1, the cold reading's rule. `full`: the PID asks for (nearly) full power and the
    /// transformer limit does not hold it off (a heater held off does not warm the tip either). True: switch the
    /// heater off now.
    bool powerUpdate(TimePoint now,
                     Centi     tempC,
                     bool      full) {
        if(fault() != TipFault::none || !full || testing()) {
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
        if(proven_ > Charge{}) {
            anchor(now, tempC);
            return false;
        }
        if(!fastWindow_) {
            if(tempC < fastCheckBelow) { anchor(now, tempC); }
            return false;
        }
        if(now - windowSince_ < limits_->fastRiseWindow) { return false; }
        if(tempC - fromC_ < limits_->fastMinRise) {
            startSensorTest(TipFault::noRise, now);
            return false;
        }
        anchor(now, tempC);
        return false;
    }

    /// Every tip conversion. `raw`: the ADC result (16 samples summed), `sampleC`: this conversion alone,
    /// `tempC`: the reading the PID gets (the mean of this conversion and the one before), `setpointC`: what the loop
    /// regulates to now, `tipRemoved`: the handle's remove signal. True: switch the heater off now.
    bool conversion(TimePoint     now,
                    std::uint16_t raw,
                    Centi         sampleC,
                    Centi         tempC,
                    Centi         setpointC,
                    bool          tipRemoved) {
        lastTempC_ = tempC;
        // Er10: against the conversion before - the mean of the two hides a reading that jumps between them
        bool const jump
          = haveSample_ && TipReading::distance(sampleC, lastSampleC_) > limits_->jumpMax;
        lastSampleC_ = sampleC;
        haveSample_  = true;
        auto const f = fault();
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
            if(tempC > overRangeResume_) {
                plausible_ = false;
            } else if(!plausible_) {
                plausible_      = true;
                plausibleSince_ = now;
            } else if(now - plausibleSince_ >= safetyConfig::overRangeRecoverHold) {
                recover();
            }
            return false;
        }

        // an open thermocouple at the top rail; with the tip out of the handle anything may come. A reading that jumps is Er10's: the
        // mean of an open input's two ends (~350) is above a C120's limit
        if(!tipRemoved && !jump && tempC > overRange_) {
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

        follow(tempC);
        if(testing()) {
            if(tipRemoved) {
                restartWindows();   // nothing to test: the next heat-up is watched from its beginning
                return false;
            }
            return sensorTest(now, setpointC);
        }
        answeredHeat(now, setpointC);
        // Er6 at a reading, not at the current sample that fills the window: up to a frame of heat lies between them, and a
        // look at the other connectors moves it - the rise and the charge belong to the same moment
        if(charging_ && charge_ >= limits_->riseChargeWindow) {
            charging_
              = false;   // judged; a new window only while the reading is still below riseChargeBelow
            if((tempC - chargeFromC_) * limits_->chargePerRise < charge_) {
                startSensorTest(TipFault::tooLittleRise, now);
                return false;
            }
        }

        if(blockCount_ == 0) {
            blockSince_ = now;
            rawMin_     = raw;
            rawMax_     = raw;
        }
        rawMin_ = std::min(rawMin_, raw);
        rawMax_ = std::max(rawMax_, raw);
        ++blockCount_;
        if(now - blockSince_ < limits_->stuckWindow) { return false; }

        bool const heated = blockHeated_ * safetyConfig::stuckMinHeatedDen
                         >= blockHalfCycles_ * safetyConfig::stuckMinHeatedNum;
        bool const flat
          = static_cast<std::uint32_t>(rawMax_ - rawMin_) <= safetyConfig::stuckMaxSpanRaw;
        blockCount_      = 0;
        blockHalfCycles_ = 0;
        blockHeated_     = 0;
        if(heated && flat) { return trip(TipFault::stuck); }
        return false;
    }

    /// A whole look at the other connectors (SecondTool.hpp), `seen`: a cartridge in one of them. True: switch the heater
    /// off now. The frame it took had no heat on purpose: Er6's window goes on over it.
    bool others(TimePoint now,
                bool      seen) {
        // a window alive when the look began: its last heat at most heatGap before the look, whose end this is
        if(charging_ && now - chargedAt_ <= limits_->heatGap + (maxHalfCycle * lookLasts)) {
            chargedAt_ = now;
        }
        othersRun_   = seen ? othersRun_ + 1 : 0;
        auto const f = fault();
        if(f == TipFault::secondTool) {
            if(seen) {
                heldSince_ = now;
            } else if(now - heldSince_ >= safetyConfig::secondToolRecoverHold) {
                recover();
            }
            return false;
        }
        // Er7 too: its probe would heat the other one
        if((f != TipFault::none && f != TipFault::noCurrent)
           || othersRun_ < safetyConfig::secondToolLooks)
        {
            return false;
        }
        return hold(TipFault::secondTool, now);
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

        // Er3's share of heat: here, at every half-cycle - the readings that count lie in the heat's gaps
        ++blockHalfCycles_;
        if(heated) { ++blockHeated_; }

        if(!heated) {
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

        // Er2 / Er5: the heat, at least at nominalPeak - a current sensor that reads low does not stretch the bounds
        auto const counted
          = chargeOf(std::max(amps, limits_->nominalPeak), std::min(now - heatAt_, maxHalfCycle));
        heatAt_ = now;
        if(proven_ > Charge{}) {
            proven_ = std::max(proven_ - counted, Charge{});
        } else {
            noRiseOwed_ += counted;
        }
        unreachedOwed_ += counted;
        if(noRiseOwed_ >= limits_->noRiseCharge) {
            startSensorTest(TipFault::slowRise, now);
            return false;
        }
        if(unreachedOwed_ >= limits_->unreachedCharge) {
            startSensorTest(TipFault::fullPowerTooLong, now);
            return false;
        }

        // Er6: the charge drawn from a cold reading against the rise, over riseChargeWindowAs
        // a gap (heatGap) ends the window: the tip lost heat in it
        if(charging_ && now - chargedAt_ > limits_->heatGap) { charging_ = false; }
        if(!charging_) {
            if(lastTempC_ < riseChargeBelow && proven_ == Charge{}) {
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
        return false;   // judged at the next reading: conversion()
    }

    /// Tweezers' arm: a burst of heat moved its reading as it should. No answer is owed any more: a joint took the heat.
    void sensorAlive() {
        if(fault() == TipFault::none && !testing()) { restartWindows(); }
    }

    /// Tweezers' arm: a burst of heat hardly moved its reading (PulseResponse.hpp). Latched as Er6: too little rise for the heat.
    bool weakSensor() { return fault() == TipFault::none && trip(TipFault::tooLittleRise); }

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

    /// The sensor test's pause is on: the heater stays off, no fault.
    [[nodiscard]] bool testing() const { return testFor_ != TipFault::none; }

    /// Sensor tests begun since the boot.
    [[nodiscard]] std::uint32_t sensorTests() const { return sensorTests_; }

    /// How far the averaged reading stands above its lowest since the heat began (Er2 wants riseMin).
    [[nodiscard]] Centi riseSeen() const {
        return haveMean_
               ? TipReading::centi(riseMeanQ_ >> safetyConfig::riseAverageShift) - riseLow_
               : Centi{};
    }

private:
    /// The reading's mean, every conversion without a fault.
    void follow(Centi tempC) {
        auto const c = TipReading::count(tempC);
        riseMeanQ_   = haveMean_ ? riseMeanQ_ + c - (riseMeanQ_ >> safetyConfig::riseAverageShift)
                                 : c * (std::int32_t{1} << safetyConfig::riseAverageShift);
        haveMean_    = true;
    }

    [[nodiscard]] Centi riseMean() const {
        return TipReading::centi(riseMeanQ_ >> safetyConfig::riseAverageShift);
    }

    void startSensorTest(TipFault  why,
                         TimePoint now) {
        testFor_   = why;
        testSince_ = now;
        haveMean_
          = false;   // the mean lags at full power (14 conversions a second): it starts at the pause's first
        // on cold metal a tweezers' tip has fallen before the pause's first reading: against the last one with heat
        bool const fallsAtOnce = limits_->provenCharge > Charge{} && lastTempC_ < riseChargeBelow;
        testHigh_              = fallsAtOnce ? lastTempC_ : Centi::min();
        ++sensorTests_;
    }

    /// The pause: passed once the mean stands sensorTestFall below its highest - the heat goes into a joint, the
    /// sensor lives -, or has run on to the setpoint. Failed after sensorTestLimit: asked once more after a little more
    /// heat, then the latched fault.
    bool sensorTest(TimePoint now,
                    Centi     setpointC) {
        auto const mean = riseMean();
        testHigh_       = std::max(testHigh_, mean);
        if(testHigh_ - mean >= limits_->sensorTestFall || mean + reachedWithin >= setpointC) {
            restartWindows();
            // a cold reading that fell at once: metal takes the heat away. Above, a weak sensor's hot tip falls as fast
            if(testHigh_ < fastCheckBelow / 2) { proven_ = limits_->provenCharge; }
            return false;
        }
        if(now - testSince_ < limits_->sensorTestLimit) { return false; }
        if(testFor_ == TipFault::tooLittleRise) { return trip(testFor_); }
        if(failedOnce_ != TipFault::none) { return trip(failedOnce_); }
        auto const why = testFor_;
        restartWindows();
        failedOnce_ = why;
        riseLow_    = mean;
        if(why == TipFault::fullPowerTooLong) {
            unreachedOwed_ = limits_->unreachedCharge - limits_->unreachedAgainCharge;
        } else {
            noRiseOwed_ = limits_->noRiseCharge - limits_->noRiseAgainCharge;
        }
        return false;
    }

    /// Er2 / Er5's reading side, every conversion without a fault: the allowance drains the heat owed, and a rise of
    /// riseMin above the lowest mean since the heat began - or the setpoint reached - is the answer the heat was owed
    /// (TimingConfig.hpp).
    void answeredHeat(TimePoint now,
                      Centi     setpointC) {
        auto const drain
          = chargeOf(limits_->heatAllowance, std::min(now - conversionAt_, maxReadingGap));
        conversionAt_  = now;
        noRiseOwed_    = std::max(noRiseOwed_ - drain, Charge{});
        unreachedOwed_ = std::max(unreachedOwed_ - drain, Charge{});

        auto const mean = riseMean();
        if(mean + reachedWithin >= setpointC) {
            noRiseOwed_    = Charge{};
            unreachedOwed_ = Charge{};
            failedOnce_    = TipFault::none;
            riseLow_       = mean;
        } else if(noRiseOwed_ == Charge{} || mean < riseLow_) {
            riseLow_
              = mean;   // nothing owed yet (idle, cooling): the reference follows; or a new low
        } else if(mean - riseLow_ >= riseMin) {
            noRiseOwed_ = Charge{};   // it rose: the heat was answered, a new reference
            if(failedOnce_ != TipFault::fullPowerTooLong) { failedOnce_ = TipFault::none; }
            riseLow_ = mean;
        }
    }

    void anchor(TimePoint now,
                Centi     tempC) {
        windowSince_ = now;
        fromC_       = tempC;
        fastWindow_  = tempC < fastCheckBelow;
    }

    /// Every window starts again: the next heat-up is watched from its beginning.
    void restartWindows() {
        fullPower_       = false;
        noRiseOwed_      = Charge{};
        unreachedOwed_   = Charge{};
        testFor_         = TipFault::none;
        failedOnce_      = TipFault::none;
        blockCount_      = 0;
        blockHalfCycles_ = 0;
        blockHeated_     = 0;
        overRangeRun_    = 0;
        jumpRun_         = 0;
        noCurrentRun_    = 0;
        charging_        = false;
        plausible_       = false;
        probing_         = false;
    }

    /// The windows restart at recover(): a latched fault never needs them again.
    bool trip(TipFault why) {
        fault_.store(why, std::memory_order_relaxed);
        return true;
    }

    bool hold(TipFault  why,
              TimePoint now) {
        heldSince_ = now;
        return trip(why);
    }

    void recover() {
        proven_ = Charge{};
        restartWindows();
        haveMean_ = false;   // the reading was not one: the mean starts at the next
        fault_.store(TipFault::none, std::memory_order_relaxed);
    }

    std::atomic<TipFault> fault_{TipFault::none};
    std::uint32_t         othersRun_{};   // Er11: looks in a row that saw a second tool
    Limits const*         limits_{&c245Limits};

    bool      fullPower_{false};
    bool      fastWindow_{false};
    TimePoint windowSince_{};

    // Er2 / Er5: the heat owed an answer (mA x ticks), the reading's mean (0.01 °C << riseAverageShift) and its lowest
    Charge       noRiseOwed_{};
    Charge       unreachedOwed_{};
    Charge       proven_{};   // heat left before Er1, Er2 and Er6 ask again
    std::int32_t riseMeanQ_{};
    bool         haveMean_{false};
    Centi        riseLow_{};
    TimePoint    conversionAt_{};
    TimePoint    heatAt_{};
    MilliAmps    lastHeatedCurrent_{};

    // the sensor test: what it would latch (none: no test), since when, and the mean's highest in it
    TipFault      testFor_{TipFault::none};
    TimePoint     testSince_{};
    Centi         testHigh_{};
    std::uint32_t sensorTests_{};
    TipFault      failedOnce_{
      TipFault::none};   // what the first failed test was for: the next one latches it

    Centi fromC_{};
    Centi lastTempC_{};

    std::uint32_t overRangeRun_{};
    Centi         overRange_{safetyConfig::overRange};
    Centi         overRangeResume_{safetyConfig::overRangeResume};
    std::uint32_t jumpRun_{};
    Centi         lastSampleC_{};
    bool          haveSample_{false};
    bool          plausible_{false};   // Er4 / Er10: the reading plausible since plausibleSince_
    TimePoint     plausibleSince_{};

    TimePoint     blockSince_{};
    std::uint16_t rawMin_{};
    std::uint16_t rawMax_{};
    std::uint32_t blockCount_{};
    std::uint32_t
      blockHalfCycles_{};   // in the block, and the heated ones: counted at every half-cycle's peak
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
