// src/TipReading.hpp: the ADC interrupt's integer arithmetic against the float it replaced (Temp::adcCallback before
// 2026-11-07: count * 0.01115 °C, the mean of two), over every input it can get; the
// calibration (offset + count x perCount) against its exact line, at its limits.
#include "Check.hpp"
#include "TipReading.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>

int main() {
    using namespace TipReading;

    Test::testCase("every 16-bit count: within 0.02 °C of count * 0.01115, never above it");
    {
        double worst = 0;
        bool   below = true;
        for(std::uint32_t c = 0; c <= 0xFFFF; ++c) {
            double const exact = c * 0.01115;
            double const got
              = count(temperature(static_cast<std::uint16_t>(c), defaultCalibration)) / 100.0;
            worst = std::fmax(worst, std::fabs(got - exact));
            below = below && got <= exact + 0.005;   // rounded to 0.01 °C: up to half a step above
        }
        std::printf("  worst %.4f °C\n", worst);
        Test::check(worst < 0.02, "close");
        Test::check(below, "the Q15 factor is a hair low, rounded to nearest");
        Test::check(count(temperature(10'075, defaultCalibration)) == 11'234,
                    "the no-tip floor, 10075 counts: 112.34 °C");
        Test::check(count(temperature(0, defaultCalibration)) == 0, "zero");
        Test::check(valid(defaultCalibration), "the default is a valid calibration");
    }

    Test::testCase(
      "a calibration: within half a step of offset + count x perCount, every count, at its limits");
    {
        auto const cal = [](std::uint16_t q15, std::int16_t offset) {
            return Calibration{
              .perCount = PerCount{   q15, centiDegCQ15},
              .offset   = Offset{offset,    centiDegC}
            };
        };
        bool same = true;
        for(auto const c :
            {cal(minPerCount.numerical_value_in(centiDegCQ15),
                 maxOffset.numerical_value_in(centiDegC)),
             cal(maxPerCount.numerical_value_in(centiDegCQ15),
                 static_cast<std::int16_t>(-maxOffset.numerical_value_in(centiDegC))),
             cal(27'650, -2'500)})
        {
            Test::check(valid(c), "inside the limits");
            auto const k = c.perCount.numerical_value_in(centiDegCQ15) / 32'768.0;
            auto const o = c.offset.numerical_value_in(centiDegC);
            for(std::uint32_t n = 0; n <= 0xFFFF; ++n) {
                double const exact = o + n * k;
                auto const   got   = count(temperature(static_cast<std::uint16_t>(n), c));
                same               = same && std::fabs(got - exact) <= 0.5;
            }
        }
        Test::check(same,
                    "the line, rounded to 0.01 °C - no overflow at the largest gain and count");
        Test::check(count(temperature(30'000, cal(40'960, 2'000))) == 2'000 + 37'500,
                    "30000 counts at 1.25 centidegrees a count, 20 °C offset: 395.00 °C");
        Test::check(!valid(cal(18'267, 0)) && !valid(cal(36'536, 15'001))
                      && !valid(cal(36'536, -15'001)),
                    "one past a limit: not valid");
    }

    Test::testCase("the mean of two");
    {
        Test::check(mean(centi(11'234), centi(61'905)) == centi(36'569),
                    "the no-tip alternation's mean");
        Test::check(mean(centi(1), centi(2)) == centi(1), "rounds down a half (0.005 °C)");
    }

    Test::testCase("whole degrees, the distance");
    {
        Test::check(degrees(450) == centi(45'000), "450 °C");
        Test::check(distance(centi(5), centi(-7)) == centi(12)
                      && distance(centi(-7), centi(5)) == centi(12),
                    "distance");
    }
    return Test::finish();
}
