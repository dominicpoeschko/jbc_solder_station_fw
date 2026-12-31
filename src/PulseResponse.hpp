#pragma once
// The watch over a C120's sensor that has lost most of its signal: it reaches the setpoint and its tip stays at a multiple of it. No
// rule on heat and rise tells it from a heavier tip or a joint (TimingConfig.hpp c120Rules). What tells it: how far a known burst of
// heat lifts the reading right away - the thermocouple sits next to the heater, whatever the tip touches takes the heat later.
//
// An arm that has had `owedLimit` half-cycles of heat more than it needs in air is asked: `offFrames` frames without heat, two with
// all they can give, and the readings before, after and between compared. A sensor alive goes on; a weak answer is asked for
// twice more, and their mean latches (Er6). In air at the setpoint a healthy arm is never asked.
//
// Measured 2026-12-29 (plans/jbc_tweezers_48v/PLAN.md "The weak sensor"): a half-cycle of heat lifts the reading by 3.9 .. 7 °C as
// read, both arms, 100 to 320 °C as read, in air and in joints; the heat to hold 184 as read (350 °C) is 0.2 half-cycles a frame.
#include "TipReading.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <utility>

struct PulseResponse {
    using Centi = TipReading::Centi;

    enum class Heat : std::uint8_t { regulated, off, full };

    /// Heat above the need in air, in 1/1000 half-cycles: this much and the arm is asked. A heat-up to 350 °C takes ~45 half-cycles.
    static constexpr std::int32_t whole     = 1000;
    static constexpr std::int32_t owedLimit = 60 * whole;
    /// After an answer: this much less than nothing owed, a big joint is not asked all the time.
    static constexpr std::int32_t answered = -90 * whole;
    /// The need in air a frame, 1/1000 half-cycles per °C as read: a healthy arm's and a quarter.
    static constexpr std::int32_t airPerDegree = 2;
    /// A reading that falls this far in one frame is asked about at once: a contact that has gone bad, or a big joint.
    static constexpr std::int32_t sudden = TipReading::count(TipReading::degrees(40));

    static constexpr std::uint8_t offFrames = 6;
    static constexpr std::uint8_t readings  = offFrames + 2;
    /// The burst must have come: 5 half-cycles in two frames, 4 with one lost.
    static constexpr std::int32_t burstMin = 4;
    /// One answer of this much a half-cycle is a sensor alive; below it `asks` of them decide by their mean.
    static constexpr std::int32_t aliveFrom = 320;
    static constexpr std::int32_t weakBelow = 230;
    static constexpr std::uint8_t asks      = 3;
    /// Less than this is no answer: the tip has just touched something. A sensor this dead is Er1 .. Er3's.
    static constexpr std::int32_t noAnswer = 40;
    /// Falling faster than this without heat (two readings' sum in two frames; ~6 in air): it lies on metal that takes the heat
    /// away, which spoils the answer and keeps it from getting hot. Not judged.
    static constexpr std::int32_t quenched = TipReading::count(TipReading::degrees(14));
    /// No test below this. The lower half-wave's reading is on the amplifier's floor even earlier, at 107 (arm A) and 112 °C (B):
    /// Tweezers::Pair gives 0 for it.
    static constexpr Centi lowest = TipReading::degrees(80);
    /// A test begins above this (real 238 °C): in air it must not cool onto the floor. A weak sensor at a lower setpoint is not found.
    static constexpr Centi startAbove = TipReading::degrees(120);
    /// A test that came to nothing is not begun again before the arm has had this much heat: it must not starve the arm.
    static constexpr std::int32_t brokenOff = owedLimit - (12 * whole);

    enum class Answer : std::uint8_t { none, alive, weak };

    /// A frame's reading of this arm (the half-wave's shift taken off), `number`: the frame's, `heated`: the half-cycles of heat it
    /// got since the last one, `free`: nothing else holds the heat back. `weak`: a fault.
    constexpr Answer reading(std::uint8_t number,
                             Centi        level,
                             std::int32_t heated,
                             bool         free) {
        bool const next = static_cast<std::uint8_t>(number_ + 1U) == number;
        number_         = number;
        auto const need
          = std::max(TipReading::count(level) / TipReading::count(TipReading::degrees(1)), 0)
          * airPerDegree;
        owed_ = std::clamp(owed_ + (heated * whole) - need, std::min(owed_, 0), owedLimit);
        if(next && level >= lowest && before_ - TipReading::count(level) >= sudden) {
            owed_ = owedLimit;
        }
        auto const last = std::exchange(before_, TipReading::count(level));
        if(!free || !next || level < lowest) {
            // cooled below it in the pause, and fast: metal takes the heat, no tip that a weak sensor lets glow falls like that
            if(at_ != 0) { owed_ = free && next && from_ - last > quenched ? answered : brokenOff; }
            at_ = 0;
            return Answer::none;
        }
        if(at_ == 0) {
            if(owed_ >= owedLimit && level >= startAbove) {
                at_   = 1;
                from_ = before_;
            }
            return Answer::none;
        }
        levels_[at_ - 1U] = TipReading::count(level);
        if(at_ > offFrames) { burst_[at_ - offFrames - 1U] = heated; }
        if(at_ < readings) {
            ++at_;
            return Answer::none;
        }
        at_ = 0;
        return judge();
    }

    /// What the arm gets until its next reading.
    [[nodiscard]] constexpr Heat heat() const {
        return at_ == 0 ? Heat::regulated : at_ > offFrames ? Heat::full : Heat::off;
    }

    [[nodiscard]] constexpr bool testing() const { return at_ != 0; }

    constexpr void forget() { *this = PulseResponse{}; }

    /// The last test's answer, as read, a half-cycle of heat; 0 before the first.
    [[nodiscard]] constexpr Centi last() const { return TipReading::centi(last_); }

    [[nodiscard]] constexpr std::uint32_t tests() const { return tests_; }

private:
    constexpr Answer judge() {
        owed_ = brokenOff;
        if(burst_[0] + burst_[1] < burstMin) { return Answer::none; }
        // pairs of frames: the half-waves' difference cancels; what the pairs before the burst say about the cooling comes off
        constexpr std::size_t o      = offFrames;
        auto const            before = levels_[o - 4] + levels_[o - 3];
        auto const            rest   = levels_[o - 2] + levels_[o - 1];
        auto const            after  = levels_[o] + levels_[o + 1];
        // the first frame's heat is in both readings after it, the second one's in the last
        last_ = (after - (2 * rest) + before) / ((2 * burst_[0]) + burst_[1]);
        ++tests_;
        if(before - rest > quenched) {
            owed_ = answered;
            return Answer::none;
        }
        if(last_ < noAnswer) { return Answer::none; }
        sum_ += last_;
        ++asked_;
        bool const alive = last_ >= aliveFrom || (asked_ == asks && sum_ >= weakBelow * asks);
        if(!alive && asked_ < asks) {
            owed_ = owedLimit;   // once more at once
            return Answer::none;
        }
        sum_   = 0;
        asked_ = 0;
        owed_  = answered;
        return alive ? Answer::alive : Answer::weak;
    }

    std::array<std::int32_t, readings> levels_{};
    std::array<std::int32_t, 2>        burst_{};
    std::int32_t                       owed_{};
    std::int32_t                       before_{};
    std::int32_t                       from_{};   // the reading a test began at
    std::int32_t                       last_{};
    std::uint32_t                      tests_{};
    std::uint8_t                       number_{};
    std::uint8_t                       at_{};    // 0: no test; n: its n-th reading is the next
    std::int32_t                       sum_{};   // of the answers since the last verdict
    std::uint8_t                       asked_{};
};
