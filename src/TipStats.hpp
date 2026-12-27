#pragma once
// What the tip conversions tell beyond the reading, for the remote's 1 Hz metrics (remote/Remote.hpp):
// - the single conversions after an UNHEATED half-cycle, by the mains polarity: their difference is the alternating
//   error the two-sample mean cancels (plans/jbc_measurement_control/measurement.md "Q1": the common switch's snubber
//   current and the transformer's displacement current through the thermocouple loop, both at their peak at the
//   crossing; estimated +-1-6 °C, never measured);
// - the conversions after a HEATED half-cycle against the unheated ones: the front end's recovery from the rail a
//   heated half-cycle drives it to, plus the heater-to-junction gradient (measurement.md "Q1", run_sheet.md M2);
// - when the ADC's results came (src/AdcTiming.hpp): the tip result is when the heater may switch on after a crossing,
//   the current result's when the 1-Wire window after compare 0 may open (HalfCycleTimer::quietFor).
// Filled by the ADC interrupt (Temp::adcCallback), taken by the main loop under a critical section; integers only.
// Both differences are taken at a steady reading: a reading that moves by r per half-cycle adds up to r to them
// (the classes alternate), so judge them with the duty and the slope of the same second.
#include "TipReading.hpp"

#include <algorithm>
#include <cstdint>

/// `T`: the half-cycle timer's counts (HalfCycleTimer, 3 MHz), as a std::chrono duration.
template<typename T>
struct TipStats {
    using Centi = TipReading::Centi;
    using Ticks = T;

    /// One class of conversions: their sum and how many.
    struct Sum {
        Centi         sum{};
        std::uint16_t n{};

        void add(Centi c) {
            // a main loop that stops taking (10 s of conversions): the sums stop, nothing overflows
            if(n < maxSamples) {
                sum += c;
                ++n;
            }
        }
    };

    static constexpr std::uint16_t maxSamples = 1'000;
    static_assert(maxSamples * (731 + 150) * 100LL < (1LL << 31U),
                  "the largest reading, offset included, times maxSamples fits a Centi");

    /// After an unheated half-cycle, by the zero-cross detector's edge flag (one polarity each - which is not known,
    /// but it is the same one every time while no crossing is missed).
    Sum   unheatedFirst{};
    Sum   unheatedSecond{};
    Sum   afterHeated{};
    Ticks tipLatest{};       ///< the latest tip result after its crossing
    Ticks currentLatest{};   ///< the latest current result after compare 0

    /// A tip conversion: `sample` the conversion alone, `firstEdge` the edge flag of its crossing, `heatedNow` whether
    /// the half-cycle it starts is heated (what the next conversion follows), `sinceCrossing` the timer at its
    /// interrupt.
    void tip(Centi sample,
             bool  firstEdge,
             bool  heatedNow,
             Ticks sinceCrossing) {
        auto& to = heatedLast_ ? afterHeated : firstEdge ? unheatedFirst : unheatedSecond;
        to.add(sample);
        heatedLast_ = heatedNow;
        tipLatest   = std::max(tipLatest, sinceCrossing);
    }

    /// A current conversion's interrupt, `sincePeak` after compare 0 started it.
    void current(Ticks sincePeak) { currentLatest = std::max(currentLatest, sincePeak); }

    /// What came since the last take(); the classification of the next conversion carries on.
    TipStats take() {
        auto const t = *this;
        *this        = TipStats{};
        heatedLast_  = t.heatedLast_;
        return t;
    }

    /// The mean of a class in 0.01 °C (a division: the main loop, once a second).
    static Centi mean(Sum const& s) {
        return TipReading::centi(TipReading::count(s.sum) / static_cast<std::int32_t>(s.n));
    }

private:
    bool heatedLast_{};
};
