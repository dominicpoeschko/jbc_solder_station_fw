// The fixed order of heat, holder sensing and reading (src/HeatFrame.hpp): at every duty the same slots, the heat asked for
// delivered, no DC in the transformer.
#include "Check.hpp"
#include "HeatFrame.hpp"

#include <algorithm>
#include <cstdint>
#include <cstdlib>

int main() {
    Test::testCase(
      "every duty: a reading once a frame, never after heat or the holder's pulse, the polarities "
      "balanced");
    for(std::int32_t out = 0; out <= HeatFrame::whole; ++out) {
        HeatFrame     f{};
        bool          positive    = false;
        std::int32_t  heated      = 0;
        std::int32_t  balance     = 0;
        std::uint32_t sinceHeat   = 99;
        std::uint32_t sincePulse  = 99;
        std::uint32_t sinceRead   = 0;
        std::uint32_t leastIdle   = 99;
        bool          readingOk   = true;
        bool          balanced    = true;
        bool          clearOk     = true;
        bool          lastReading = false;
        bool          alternates  = true;
        constexpr int frames      = 1000;
        for(std::uint32_t i = 0; i != frames * HeatFrame::length; ++i) {
            positive = !positive;
            f.crossing();
            ++sinceHeat;
            ++sincePulse;
            ++sinceRead;
            if(f.clear() && !f.reading()) {
                clearOk
                  = clearOk && sinceHeat > HeatFrame::settled && sincePulse >= HeatFrame::settled;
            }
            if(f.reading()) {
                readingOk   = readingOk && sinceHeat >= 2 && sincePulse >= HeatFrame::length
                           && (i < HeatFrame::length || sinceRead == HeatFrame::length);
                alternates  = alternates && (i < HeatFrame::length || positive != lastReading);
                lastReading = positive;
                sinceRead   = 0;
                if(i != 0) { leastIdle = std::min(leastIdle, sinceHeat - 1); }
                f.begin(out);
            }
            if(f.senseHolder()) { sincePulse = 0; }
            if(f.due(positive)) {
                f.heated(positive);
                ++heated;
                balance += positive ? 1 : -1;
                sinceHeat = 0;
            }
            balanced = balanced && std::abs(balance) <= 1;
        }
        Test::check(
          readingOk,
          "a reading every frame, a slot without heat before it, the pulse a frame before");
        Test::check(clearOk, "the others clear of heat and pulse");
        Test::check(alternates, "the readings take both polarities in turn");
        Test::check(balanced, "within one half-cycle");
        auto const asked = std::min(out, HeatFrame::whole * 6 / 7) * frames * 7;
        // short by the balance near the last slot: up to 0.8 % of the full power at 82 .. 86 %
        Test::check(std::abs((heated * HeatFrame::whole) - asked)
                      <= HeatFrame::whole * frames * 7 / 100,
                    "the heat asked for, up to 6 of 7, within 1 % of the full power");
        Test::check(out > 420 || leastIdle >= 3,
                    "three idle half-cycles before a reading up to 42 %");
    }

    Test::testCase("heat a hold refused is not made up for once nothing is asked");
    {
        // the station, 2026-12-29: the first reading after boot asked for heat, Er10 held it off for seven minutes, the
        // gains were set to 0 meanwhile - and the release heated one half-cycle (12 A)
        HeatFrame  f{};
        bool       positive = false;
        auto const next     = [&](std::int32_t out) {
            positive = !positive;
            f.crossing();
            if(f.reading()) { f.begin(out); }
            return f.due(positive);
        };
        bool asked = false;
        for(int i = 0; i != 70; ++i) {
            asked = next(HeatFrame::whole) || asked;
        }   // refused: no heated()
        Test::check(asked, "the debt was there");
        while(f.slot != HeatFrame::length - 1) { next(0); }
        bool heats = false;
        for(int i = 0; i != 700; ++i) { heats = next(0) || heats; }
        Test::check(!heats, "no half-cycle at output 0");
    }
    return Test::finish();
}
