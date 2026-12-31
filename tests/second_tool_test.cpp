// The look for a tool in another connector (src/SecondTool.hpp) on the frame it lives in (src/HeatFrame.hpp): which connector
// the amplifier is on at every crossing, and what a disturbed look does. No clock is read.
#include "Check.hpp"
#include "HeatFrame.hpp"
#include "HeatedSocket.hpp"
#include "SecondTool.hpp"

#include <array>
#include <cstdint>

namespace {

constexpr std::uint16_t high = 65'520;
constexpr std::uint16_t low  = 1'200;

/// The station around it: the amplifier follows next() and overdue(), as Temp::adcCallback does it.
struct Bench {
    std::uint8_t                 own{1};
    HeatFrame                    frame{};
    SecondTool                   others{};
    std::array<std::uint16_t, 4> tool{};   // [connector]: raw of the cartridge there, 0: empty
    std::uint8_t                 amplifier{own};
    bool                         positive{false};
    bool                         wantsHeat{true};
    bool                         held{false};
    bool empty{false};   // the heated connector: the others read only through their own tip switch
    std::uint8_t  closed{own};   // whose tip switch is closed
    std::uint32_t holderPulses{};
    bool          steady{false};   // empty: its reading does not jump any more
    std::uint32_t settling{};
    std::uint8_t  before{own};
    std::uint32_t scans{};
    std::uint32_t wrongRest{};
    bool          scanBefore{false};
    int           skipPeakAt{-1};   // this slot's peak never comes
    std::uint32_t looks{};
    std::uint32_t whole{};             // looks that read both
    std::uint32_t foreignReadings{};   // PID readings with another connector on the amplifier
    bool          heatInLook{false};
    bool          due{false};
    std::uint32_t readsOf[4]{};

    void halfCycle() {
        positive = !positive;
        frame.crossing();
        if(frame.clear() && !others.scanning()) {
            foreignReadings
              += amplifier != own || (empty && closed != own) || settling != 0 ? 1U : 0U;
        }
        if(frame.reading()) {
            frame.begin(wantsHeat ? HeatFrame::whole : 0);
            frame.looking = others.begin(own,
                                         wantsHeat,
                                         held,
                                         !empty   ? SecondTool::Heated::ready
                                         : steady ? SecondTool::Heated::back
                                                  : SecondTool::Heated::open);
            looks += frame.looking ? 1U : 0U;
        }
        if(settling != 0) { --settling; }
        auto const          at  = settling != 0 ? before : amplifier;
        std::uint16_t const raw = tool[at] != 0 && (!empty || closed == amplifier) ? tool[at]
                                : positive                                         ? high
                                                                                   : low;
        if(frame.looking) {
            if(others.overdue(own, frame.slot)) {
                amplifier = own;
                closed    = own;
            }
            ++readsOf[amplifier];
            if(others.take(own,
                           frame.slot,
                           raw,
                           TipReading::temperature(raw, TipReading::defaultCalibration)))
            {
                ++whole;
            }
        }
        due = frame.due(positive);
        if(due) {
            frame.heated(positive);
            heatInLook = heatInLook || frame.looking;
        }
        if(frame.looking && skipPeakAt != static_cast<int>(frame.slot)) {
            if(auto const to = others.next(own, frame.slot)) {
                if(others.scanning()) {
                    // measured: up to 0.1 s, before that the state before the changeover
                    before   = amplifier;
                    settling = 12;
                    closed   = *to;
                }
                amplifier = *to;
            }
        }
        holderPulses += frame.senseHolder() ? 1U : 0U;
        // the switch-off before every crossing writes atRest(): what this half-cycle's peak closed, no other
        wrongRest += others.atRest(own) != Protocol::tipSwitch(empty ? closed : own) ? 1U : 0U;
        scans += others.scanning() && !scanBefore ? 1U : 0U;
        scanBefore = others.scanning();
    }

    void frames(int n) {
        for(int i = 0; i != n * static_cast<int>(HeatFrame::length); ++i) { halfCycle(); }
    }
};

/// Frames from one scan's start to the next one's, rounded up.
constexpr int scanPeriod = static_cast<int>(
  SecondTool::scanFrames + 2
  + (2 * SecondTool::scanSettle + SecondTool::ownSettle + 3) / HeatFrame::length);

}   // namespace

int main() {
    Test::testCase(
      "every heated connector: both others are read, two crossings each, then its own");
    for(std::uint8_t own = 1; own <= Protocol::channels; ++own) {
        Bench b{};
        b.own       = own;
        b.amplifier = own;
        b.frames(2);
        Test::check(b.looks == 1 && b.whole == 1, "one look before the first heat");
        for(std::uint8_t c = 1; c <= Protocol::channels; ++c) {
            Test::check(c == own || b.readsOf[c] == 2, "both polarities of each other one");
        }
        Test::check(!b.others.seen(), "empty: nothing seen");
        Test::check(b.foreignReadings == 0 && !b.heatInLook, "the PID reads its own, no heat");
        for(std::uint8_t c = 1; c <= Protocol::channels; ++c) {
            if(c == own) { continue; }
            Bench t{};
            t.own       = own;
            t.amplifier = own;
            t.tool[c]   = 3'300;
            t.frames(3);   // two looks
            Test::check(t.others.seen() && t.others.found().channel == c,
                        "a cartridge there is seen");
            Test::check(t.others.socket(c) == Protocol::Socket::tool
                          && t.others.socket(static_cast<std::uint8_t>(6 - own - c))
                               == Protocol::Socket::empty,
                        "two looks tell the sockets too");
        }
    }

    Test::testCase("nothing heats before a clean look, and after a doubt again");
    {
        Bench b{};
        b.tool[2]   = 3'300;
        bool heated = false;
        for(int i = 0; i != 700; ++i) {
            b.halfCycle();
            heated = heated || b.due;
        }
        Test::check(!heated, "no heat while one is seen");
        b.tool[2] = 0;
        b.frames(3);
        Test::check(b.due || b.frame.balance != 0 || b.frame.sinceHeat < 4, "heat once it is gone");
        auto const looks = b.looks;
        b.others.doubt();
        b.frames(2);
        Test::check(b.looks == looks + 1, "a doubt: one more look first");
    }

    Test::testCase("an empty input at its floor for one look: no tool shown; one that stays is");
    {
        Bench b{};
        b.frames(3);
        Test::check(b.others.socket(2) == Protocol::Socket::empty, "empty at first");
        auto const nextLook = [&] {
            for(auto const n = b.whole; b.whole == n;) { b.halfCycle(); }
        };
        b.tool[2] = 1'600;
        nextLook();
        Test::check(b.others.seen(), "the look saw something: another one follows");
        Test::check(b.others.socket(2) == Protocol::Socket::empty, "still shown as empty");
        b.tool[2] = 0;
        nextLook();
        Test::check(!b.others.seen() && b.others.socket(2) == Protocol::Socket::empty, "nothing");
        b.tool[2] = 2'200;
        nextLook();
        Test::check(b.others.socket(2) == Protocol::Socket::empty, "not yet");
        nextLook();
        Test::check(b.others.socket(2) == Protocol::Socket::tool, "a tool");
    }

    Test::testCase("one look every 32 frames while it heats or idles");
    for(bool const wants : {true, false}) {
        Bench b{};
        b.wantsHeat = wants;
        b.frames(3);
        auto const looks = b.looks;
        b.frames(320);
        Test::check(b.looks - looks == 10, "ten in 320 frames");
        Test::check(b.foreignReadings == 0 && !b.heatInLook, "none disturbs the loop");
    }

    Test::testCase("held: every frame looks");
    {
        Bench b{};
        b.held = true;
        b.frames(1);
        auto const looks = b.looks;
        b.frames(20);
        Test::check(b.looks - looks == 20, "20 in 20");
    }

    Test::testCase(
      "a peak that never comes: no verdict from the wrong connector, the PID's reading its own");
    for(int const slot : {0, 2, 4}) {
        Bench b{};
        b.tool[1]    = 9'000;   // the heated one's cartridge must not pass for a second tool
        b.skipPeakAt = slot;
        b.frames(20);
        Test::check(!b.others.seen(), "nothing seen");
        Test::check(b.foreignReadings == 0, "the amplifier back before the PID reads");
        Test::check(slot == 4 || b.whole == 0, "an incomplete look says nothing");
    }

    Test::testCase(
      "nothing in the heated connector: a scan finds the tool in another one, and that it went");
    for(std::uint8_t own = 1; own <= Protocol::channels; ++own) {
        for(std::uint8_t at = 1; at <= Protocol::channels; ++at) {
            if(at == own) { continue; }
            Bench b{};
            b.own            = own;
            b.amplifier      = own;
            b.closed         = own;
            b.empty          = true;
            b.tool[at]       = 3'300;
            auto const third = static_cast<std::uint8_t>(6 - own - at);
            b.frames(scanPeriod + 12);
            Test::check(b.others.socket(at) == Protocol::Socket::tool, "the tool");
            Test::check(b.others.socket(third) == Protocol::Socket::empty, "the empty one");
            Test::check(!b.others.seen(), "no second tool: nothing to hold the heater for");
            Test::check(b.whole == 0, "no verdict for the guard");
            b.tool[at] = 0;
            b.frames(2 * scanPeriod);
            Test::check(b.others.socket(at) == Protocol::Socket::empty, "gone");
            Test::check(b.foreignReadings == 0, "its own switch and input back for every reading");
            Test::check(b.holderPulses >= 3 * (SecondTool::scanFrames - 1),
                        "the holder is still sensed");
            Test::check(b.scans >= 3 && !b.heatInLook, "scan after scan, no heat");
            Test::check(b.wrongRest == 0, "every switch-off leaves the scanned one closed");
        }
    }

    Test::testCase("a scan's peaks that never come: no tool out of nothing");
    for(int const slot : {0, 1, 4}) {
        Bench b{};
        b.empty      = true;
        b.skipPeakAt = slot;
        b.frames(3 * scanPeriod);
        Test::check(b.foreignReadings == 0, "its own switch and input back");
        Test::check(b.others.socket(2) == Protocol::Socket::empty
                      && b.others.socket(3) == Protocol::Socket::empty,
                    "read all the same, some half-cycles later");
        Test::check(b.others.socket(2) != Protocol::Socket::tool
                      && b.others.socket(3) != Protocol::Socket::tool,
                    "nothing seen");
        Test::check(b.others.socket(1) == Protocol::Socket::unknown,
                    "and nothing said about the heated connector");
    }

    Test::testCase(
      "a cartridge goes into the heated connector after a scan: a look before the first heat");
    {
        Bench b{};
        b.tool[2] = 3'300;
        b.empty   = true;
        b.frames(20);
        b.empty     = false;
        bool heated = false;
        for(int i = 0; i != 350; ++i) {
            b.halfCycle();
            heated = heated || b.due;
        }
        Test::check(b.others.seen() && !heated, "the other one is seen, no heat");
        Test::check(b.others.socket(2) == Protocol::Socket::tool, "and known");
        b.others.forget();
        Test::check(b.others.socket(2) == Protocol::Socket::unknown,
                    "another connector: forgotten");
    }

    Test::testCase(
      "just plugged into the heated connector, Er10 still held: no tool in the others");
    {
        Bench b{};
        b.empty       = true;
        b.tool[b.own] = 3'300;
        b.frames(3 * scanPeriod);
        Test::check(b.scans >= 2, "scanned");
        Test::check(b.others.socket(2) == Protocol::Socket::empty
                      && b.others.socket(3) == Protocol::Socket::empty,
                    "not its reading taken for theirs");
    }

    Test::testCase("broken off in the middle: the next one starts anew");
    {
        Bench b{};
        b.empty = true;
        while(!b.others.scanning() || b.amplifier == b.own) { b.halfCycle(); }
        b.others.breakOff();
        b.frame.looking = false;
        b.amplifier     = b.own;
        b.closed        = b.own;
        b.settling      = 0;
        Test::check(!b.others.scanning(), "off");
        b.frames(2 * scanPeriod);
        Test::check(b.foreignReadings == 0 && b.scans >= 2, "and again");
    }

    Test::testCase("steady again, still held: no scan starts, no heat before a look");
    {
        Bench b{};
        b.frames(3);
        b.empty  = true;
        b.steady = true;
        b.frames(40);
        Test::check(b.scans == 0, "none");
        b.empty          = false;
        auto const looks = b.looks;
        b.frames(1);
        Test::check(b.looks == looks + 1 && !b.due, "a look first");
    }

    Test::testCase(
      "clean before, then pulled, and a tool elsewhere meanwhile: a look before any heat");
    {
        Bench b{};
        b.frames(3);
        Test::check(b.frame.sinceHeat < 4 || b.due, "it heats");
        b.empty     = true;
        b.wantsHeat = false;   // Er10: the caller plans no heat
        b.frames(20);
        b.tool[2]   = 3'300;
        b.empty     = false;
        b.wantsHeat = true;
        bool heated = false;
        for(int i = 0; i != 350; ++i) {
            b.halfCycle();
            heated = heated || b.due;
        }
        Test::check(b.others.seen() && !heated, "no heat on the old clean look");
        // pulled again: a scan holds nothing
        b.empty     = true;
        b.wantsHeat = false;
        b.frames(20);
        Test::check(!b.others.seen(), "a scan forgets the look's verdict");
    }

    Test::testCase("held for a second tool: whole looks, whatever the heated connector reads");
    {
        Bench b{};
        b.held  = true;
        b.empty = true;
        b.frames(10);
        Test::check(b.whole >= 9, "the guard gets its verdicts");
    }

    Test::testCase("the heated connector's own state");
    {
        HeatedSocket h{};
        for(int i = 1; i < HeatedSocket::sure; ++i) { h.update(false); }
        Test::check(h.state() == Protocol::Socket::unknown, "not at once");
        h.update(false);
        Test::check(h.state() == Protocol::Socket::tool, "after a second");
        h.update(true);
        Test::check(h.state() == Protocol::Socket::empty, "open: at once");
        for(int i = 1; i < HeatedSocket::sure; ++i) { h.update(false); }
        Test::check(h.state() == Protocol::Socket::empty, "and a second again");
        h.forget();
        Test::check(h.state() == Protocol::Socket::unknown, "forgotten");
    }

    Test::testCase("empty, cold, hot and railed inputs");
    {
        auto const c = [](std::uint16_t raw) {
            return TipReading::temperature(raw, TipReading::defaultCalibration);
        };
        Test::check(!SecondTool::occupied(c(high), c(low)), "an empty input, either order");
        Test::check(!SecondTool::occupied(c(low), c(high)), "an empty input, either order");
        Test::check(SecondTool::occupied(c(2'900), c(3'050)), "a cold cartridge");
        Test::check(SecondTool::occupied(c(40'000), c(40'700)), "one at 450 °C");
        Test::check(!SecondTool::occupied(c(high), c(high)), "both at the rail: no temperature");
    }
    return Test::finish();
}
