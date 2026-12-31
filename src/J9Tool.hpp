#pragma once
// What is plugged into J9 - one tip or tweezers - without any heat. Both arms are read as tweezers are (Tweezers.hpp: arm A through
// its own switch, then arm B through its own), and the diodes in the tweezers' stand give them away: they shift both arms'
// readings up in the positive mains half-wave and down in the other.
//
// The positive half-wave's reading less the negative one's, measured 2026-12-29 over 13 000 frames (plans/jbc_user_feedback):
//
//                 arm A (pin 2)      arm B (pin 4)
//   tweezers      +46 .. +130 °C     +53 .. +130 °C    cold (the amplifier's floor cuts the lower one off) .. 300 °C
//   C245, C470     -15 .. -10  cold     -9 .. +1          (a C470's pin 4 now and then reads open)
//                  -52 .. -44  hot      -9                (from ~60 °C on, seen up to 350; cold the floor cuts the lower one off)
//   empty         +645               +645
//   C245 handle without a tip: arm A at the amplifier's upper end in BOTH half-waves (0), arm B -8 .. +3
//
// Both shifted down there instead: tweezers too, with the half-waves named the other way round (inverted()).
//
// Anything else is not known, and what is not known is not heated: one arm of tweezers empty, a plug half in, a changing reading. An arm A
// that does not move because it is at its end is no reading: tweezers taken for one tip would be heated through both arms at once.
#include "TipReading.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>

struct J9Tool {
    using Centi = TipReading::Centi;

    enum class Kind : std::uint8_t { unknown, oneTip, tweezers };

    /// Between one tip's highest difference and the tweezers' lowest; and between their highest and an open input's.
    static constexpr Centi shifted = TipReading::degrees(25);
    static constexpr Centi open    = TipReading::degrees(200);
    /// One tip's arm A, the other way round than the tweezers': 52 at most, seen on hot ones.
    static constexpr Centi oneTipShift = TipReading::degrees(80);
    /// The amplifier's upper end is 682 °C; no tool is that hot.
    static constexpr Centi railed = TipReading::degrees(600);
    /// The same answer this many times in a row, one a frame (0.11 s).
    static constexpr std::uint8_t sure = 4;

    /// A frame's two readings: arm A in the half-wave `positive`, arm B in the other one (the crossing after it).
    constexpr void frame(bool  positive,
                         Centi a,
                         Centi b) {
        if(kind_ != Kind::unknown) { return; }
        // the frames alternate; one that does not follow the last one starts over
        if(have_ && positive == last_) { have_ = false; }
        last_                  = positive;
        a_[positive ? 1U : 0U] = a;
        b_[positive ? 0U : 1U] = b;
        if(!have_) {
            have_ = true;
            run_  = 0;
            return;
        }
        Kind const now = judge(a_, b_);
        run_           = now == candidate_ ? static_cast<std::uint8_t>(run_ + 1U) : std::uint8_t{1};
        candidate_     = now;
        if(run_ >= sure) {
            kind_     = now;
            inverted_ = now == Kind::tweezers && a_[1] < a_[0];
        }
    }

    /// The plug may be another one's now: pulled, out of the handle, the switches driven by somebody else.
    constexpr void forget() { *this = J9Tool{}; }

    [[nodiscard]] constexpr Kind kind() const { return kind_; }

    /// Tweezers whose arms read higher in the half-wave called negative.
    [[nodiscard]] constexpr bool inverted() const { return inverted_; }

    /// Each arm's [negative, positive] half-wave's reading.
    static constexpr Kind judge(std::array<Centi,
                                           2> armA,
                                std::array<Centi,
                                           2> armB) {
        Centi const a = armA[1] - armA[0];
        Centi const b = armB[1] - armB[0];
        auto const  diodes
          = [](Centi d) { return (d >= shifted && d <= open) || (d <= -shifted && d >= -open); };
        if(diodes(a) && diodes(b)) {
            return (a > Centi{}) == (b > Centi{}) ? Kind::tweezers : Kind::unknown;
        }
        // one tip hangs on arm A's pins and reads lower in the positive half-wave, tweezers higher; whatever arm B's pin 4 reads
        // then, it is not shifted by a diode
        if(a < shifted && a > -oneTipShift && armA[0] < railed && !diodes(b)) {
            return Kind::oneTip;
        }
        return Kind::unknown;
    }

private:
    std::array<Centi, 2> a_{};   // [1] the positive half-wave's
    std::array<Centi, 2> b_{};
    Kind                 kind_{Kind::unknown};
    Kind                 candidate_{Kind::unknown};
    std::uint8_t         run_{};
    bool                 have_{false};
    bool                 last_{false};
    bool                 inverted_{false};
};

/// One tip was found in J9 and is heated as one: when to ask again what is in there, because something else may be plugged in.
/// The input opened - but not merely the hold (Er10) that was running at the change: it lasts 3 s from the change on, and a
/// question changes the selection, so asking because of it went round for ever (seen 2026-12-29, twice a second).
template<typename TimePoint>
struct J9Watch {
    /// An input that has not read steady for this long after the change is open: the tool went in that moment.
    static constexpr auto settles = std::chrono::milliseconds{500};

    constexpr void selected(TimePoint now) {
        since_  = now;
        steady_ = false;
    }

    /// `open`: SecondTool::heatedOf() says so now. `removed`: the changer's signal - the tip comes out there, the handle stays plugged
    /// in; tweezers cannot take its place without the plug being out, and then the signal is gone.
    constexpr bool askAgain(TimePoint now,
                            bool      open,
                            bool      removed) {
        if(!open) {
            steady_ = true;
            return false;
        }
        return !removed && (steady_ || now - since_ >= settles);
    }

private:
    TimePoint since_{};
    bool      steady_{false};
};
