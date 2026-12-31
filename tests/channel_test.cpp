// Which outputs select a connector (src/remote/Outputs.hpp), checked on the board's own wiring: one connector's switches closed, and
// its thermocouple - no other - on the amplifier through U15's chain of changeover switches.
#include "Check.hpp"
#include "remote/Outputs.hpp"
#include "remote/Tunables.hpp"

#include <cstdint>

namespace {

enum class Source : std::uint8_t { tip1, tip2, tip3First, tip3Second, ground };

/// U15 as in the netlist (tip_control.kicad_sch): D4 = TC+, S4A tip 1, S4B - D3; S3B tip 2, S3A - D2; S2A tip 3's second,
/// S2B - D1; S1A tip 3's first, S1B ground. ADG734 table II: a 1 closes side A, a 0 side B.
Source amplifierSees(std::uint16_t pins) {
    if((pins & Protocol::tip1TcSw) != 0) { return Source::tip1; }
    if((pins & Protocol::tip2TcSw) == 0) { return Source::tip2; }
    if((pins & Protocol::tip3TcSw2) != 0) { return Source::tip3Second; }
    return (pins & Protocol::tip3TcSw1) != 0 ? Source::tip3First : Source::ground;
}

}   // namespace

int main() {
    Test::testCase("each channel: its own thermocouple and its own switch, nothing that heats");
    {
        using namespace Protocol;
        Test::check(amplifierSees(idleOutputs(1)) == Source::tip1, "channel 1 reads tip 1");
        Test::check(amplifierSees(idleOutputs(2)) == Source::tip2, "channel 2 reads tip 2");
        Test::check(amplifierSees(idleOutputs(3)) == Source::tip3First,
                    "channel 3 reads tip 3's first");
        Test::check((idleOutputs(1) & tipSwitches) == tip1Sw, "channel 1's switch");
        Test::check((idleOutputs(2) & tipSwitches) == tip2Sw, "channel 2's switch");
        Test::check((idleOutputs(3) & tipSwitches) == (tip3Sw1 | tip3Sw2),
                    "channel 3's two: with one alone the SleepSw pulse hides the thermocouple");
        for(std::uint8_t c = 1; c <= channels; ++c) {
            Test::check(tipSwitchNow(c, false) == tipSwitch(c),
                        "as ever while the holder is not sensed");
        }
        Test::check(tipSwitchNow(1, true) == tip1Sw && tipSwitchNow(2, true) == tip2Sw
                      && tipSwitchNow(3, true) == tip3Sw1,
                    "sensed through one switch: channel 3's second one makes a handle in the hand "
                    "read as in the stand");
        for(std::uint8_t c = 1; c <= channels; ++c) {
            auto const o = idleOutputs(c);
            for(std::uint8_t other = 1; other <= channels; ++other) {
                Test::check(other == c || (o & tipSwitch(other)) == 0,
                            "no other connector's switch closed");
            }
            Test::check((o & (tipComSw | select48V | sleepSw)) == 0,
                        "the common switch open, 24 V, no holder sensing");
        }
    }

    Test::testCase("tweezers in J9: arm A's switch and thermocouple, arm B's apart from them");
    {
        using namespace Protocol;
        static_assert(tweezers > channels && tweezers <= selections && connector(tweezers) == 3
                      && connector(1) == 1 && connector(2) == 2 && connector(3) == 3);
        Test::check(amplifierSees(idleOutputs(tweezers)) == Source::tip3First, "arm A read");
        Test::check((idleOutputs(tweezers) & tipSwitches) == tip3Sw1, "only its switch closed");
        Test::check(armBSwitch == tip3Sw2, "arm B's");
        Test::check(amplifierSees(armBSelect) == Source::tip3Second, "arm B read");
    }

    Test::testCase("the connector follows the only tool, and only away from an empty one");
    {
        using enum Protocol::Socket;
        using Protocol::onlyOther;
        static_assert(onlyOther({empty, tool, empty}, 1) == 2);
        static_assert(onlyOther({empty, empty, tool}, 1) == 3);
        static_assert(onlyOther({tool, unknown, empty}, 3) == 1);
        static_assert(onlyOther({tool, tool, empty}, 1) == 1, "never away from a tool");
        static_assert(onlyOther({unknown, tool, empty}, 1) == 1, "nor before it is known empty");
        static_assert(onlyOther({empty, tool, tool}, 1) == 1, "two others: not chosen");
        static_assert(onlyOther({empty, empty, unknown}, 2) == 2);
    }

    Test::testCase("the tunable: channel 1 by default, clamped to the connectors there are");
    {
        auto v = Remote::defaults();
        Test::check(Remote::rawAt(v, Remote::channel) == 1, "the default");
        v.channel = Protocol::Channel{std::uint16_t{0}, mp_units::one};
        Test::check(Remote::rawAt(Remote::sanitized(v), Remote::channel) == 1, "0 is 1");
        v.channel = Protocol::Channel{std::uint16_t{9}, mp_units::one};
        Test::check(Remote::rawAt(Remote::sanitized(v), Remote::channel) == Protocol::selections,
                    "9 is the last one");
    }
    return Test::finish();
}
