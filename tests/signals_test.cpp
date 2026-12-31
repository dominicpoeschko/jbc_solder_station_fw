// What the front shows and sounds (src/Signals.hpp, src/remote/Front.hpp), state by state as plans/jbc_user_feedback lists them. Simulated
// time only.
#include "Signals.hpp"

#include "Check.hpp"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <set>
#include <string>
#include <string_view>
#include <vector>

namespace {

using namespace std::chrono_literals;
using Front::Led;
using Front::Sound;
using Protocol::Socket;
using Protocol::State;
using Test::check;
using Test::testCase;
using Ms = Signals::Ms;

struct Bench {
    Signals            signals{};
    Signals::Now       now{};
    Signals::Out       last{};
    std::vector<Sound> sounds{};

    Bench() {
        now.at       = 0ms;
        now.endIn    = 1h;
        now.knob     = 320;
        now.solder   = 320;
        now.tip      = TipReading::degrees(20);
        now.setpoint = TipReading::degrees(320);
    }

    void step() {
        now.at += Signals::period;
        now.endIn -= Signals::period;
        if(now.standbyIn) { *now.standbyIn -= Signals::period; }
        last = signals.update(now);
        if(last.sound != Sound::none) { sounds.push_back(last.sound); }
    }

    /// Every text shown in `d`.
    std::set<std::string> run(Ms d) {
        std::set<std::string> texts;
        for(auto const end = now.at + d; now.at < end;) {
            step();
            texts.insert(text());
        }
        return texts;
    }

    [[nodiscard]] std::string text() const {
        return {last.shown.text.data(), last.shown.text.size()};
    }

    void tip(int c) { now.tip = TipReading::degrees(c); }

    /// A C245 in `channel`, at its setpoint, its names shown.
    void soldering(std::uint8_t channel = 1) {
        now.selected = channel;
        now.socket   = Socket::tool;
        now.type     = Cartridge::Type::c245;
        now.state    = State::solder;
        tip(320);
        run(5s);
        sounds.clear();
    }

    [[nodiscard]] bool only(Sound s) const { return sounds.size() == 1 && sounds.front() == s; }
};

}   // namespace

int main() {
    testCase("nothing plugged in: dashes, not a fault that looks like a defect");
    {
        Bench b{};
        b.now.socket = Socket::empty;
        b.now.fault  = TipFault::jumping;
        auto const t = b.run(5s);
        check(t == std::set<std::string>{"---"}, "dashes only");
        check(b.last.shown.led == Led::empty && !b.last.shown.blink, "a dim light");
        check(b.sounds.empty(), "silent");
    }

    testCase("a handle without a tip: the same, its Er4 is no hot tip");
    {
        Bench b{};
        b.soldering();
        b.now.socket = Socket::empty;
        b.now.fault  = TipFault::overRange;
        b.tip(682);
        check(b.run(5s) == std::set<std::string>{"---"} && b.sounds.empty(), "dashes, silent");
        b.now.socket = Socket::tool;
        b.run(1s);
        check(b.text() == "Er4", "with a tip it is a fault");
    }

    testCase("a cold tip pulled out reads 360 °C for a moment: not ready");
    {
        Bench b{};
        b.now.socket = Socket::tool;
        b.now.state  = State::solder;
        b.tip(33);
        b.run(5s);
        b.sounds.clear();
        b.tip(360);
        b.run(200ms);
        check(!b.signals.isReady(), "not yet");
        b.now.fault = TipFault::jumping;
        b.run(500ms);
        b.now.socket = Socket::empty;
        b.run(5s);
        check(b.sounds.empty() && !b.signals.isReady(), "silent");
    }

    testCase("a tool is found: its connector, then its name, one tune");
    for(std::uint8_t c = 1; c <= 3; ++c) {
        Bench b{};
        b.now.selected = c;
        b.now.state    = State::solder;
        b.now.socket   = Socket::empty;
        b.run(1s);
        b.now.socket = Socket::tool;
        b.step();
        check(b.text() == "CH" + std::to_string(c) && b.last.shown.led == Led::found, "CH");
        check(b.last.shown.points == 1U << (c - 1U), "its point");
        b.now.type   = Cartridge::Type::c470;
        auto const t = b.run(3s);
        check(t.contains("470"), "the cartridge");
        check(b.text() == " 20", "then the temperature");
        check(b.only(Sound::found), "one tune");
        b.now.socket = Socket::empty;
        b.run(1s);
        check(b.text() == "---", "pulled");
        b.now.socket = Socket::tool;
        check(b.run(3s).contains("470"), "shown again for the next one");
    }

    testCase("heating up and ready: the real temperature, orange, then green and one tone");
    {
        Bench b{};
        b.now.socket = Socket::tool;
        b.now.type   = Cartridge::Type::c245;
        b.now.state  = State::solder;
        b.run(3s);
        b.sounds.clear();
        int before = 0;
        for(int c = 20; c < 312; c += 3) {
            b.tip(c);
            b.step();
            check(b.last.shown.led == Led::heating, "breathing");
            int const shown = std::stoi(b.text());
            check(shown >= before && shown <= c, "counts up");
            before = shown;
        }
        check(b.sounds.empty(), "no tone on the way");
        b.tip(320);
        b.run(3s);
        check(b.last.shown.led == Led::ready && b.only(Sound::ready), "ready, once");
        check(b.text() == "320" || b.text() == "319", "the real one");
        // a joint
        b.tip(300);
        b.run(3s);
        check(b.last.shown.led == Led::ready, "a joint is not a heat-up");
        check(b.text() == "300" || b.text() == "301", "but it is shown");
        b.tip(320);
        b.run(3s);
        check(b.sounds.size() == 1, "nor a tone");
        b.tip(270);
        b.run(3s);
        check(b.last.shown.led == Led::heating, "50 °C missing are");
    }

    testCase("the number is steady while the reading swings");
    {
        Bench b{};
        b.soldering();
        std::set<std::string> t;
        for(int i = 0; i != 200; ++i) {
            b.tip(i % 2 == 0 ? 316 : 324);
            b.step();
            t.insert(b.text());
        }
        check(t.size() <= 2, "+-4 °C: at most two numbers");
    }

    testCase("the knob: the new setpoint blinks, steady once pressed, the reading comes back");
    {
        Bench b{};
        b.soldering();
        b.now.knob = 350;
        b.step();
        check(b.text() == "350" && b.last.shown.blink, "what the hand does");
        b.run(4s);
        check(b.text() == "350", "still");
        b.run(2s);
        check(b.text() == "320" && !b.last.shown.blink, "nobody pressed: the real one");
        b.now.knob = 351;
        b.step();
        b.now.solder = 351;
        b.step();
        check(b.text() == "351" && !b.last.shown.blink, "pressed");
        b.run(2s);
        check(b.text() == "320", "the real one again");
    }

    testCase("the stand, the changer");
    {
        Bench b{};
        b.soldering();
        b.now.state    = State::sleep;
        b.now.setpoint = TipReading::degrees(210);
        b.tip(210);
        b.run(1s);
        check(b.run(6s) == std::set<std::string>{"SLP", "210"}, "SLP and the temperature in turn");
        check(b.last.shown.led == Led::sleep && b.sounds.empty(), "blue, silent");
        b.now.state = State::remove;
        b.run(1s);
        check(b.text() == "---" && b.last.shown.led == Led::changing, "the changer");
        b.now.state    = State::solder;
        b.now.setpoint = TipReading::degrees(320);
        b.run(1s);
        check(b.last.shown.led == Led::heating, "taken out: heating");
        b.tip(320);
        b.run(2s);
        check(b.only(Sound::ready), "and says when it is hot");
    }

    testCase("standby: a warning 30 s before, hot until it is not");
    {
        Bench b{};
        b.soldering();
        b.now.standbyIn = 40s;
        b.run(9s);
        check(b.sounds.empty() && b.last.shown.led == Led::ready, "not yet");
        b.run(2s);
        check(b.only(Sound::standbySoon) && b.last.shown.led == Led::warning, "30 s before");
        check(b.text() == "320", "the temperature stays");
        b.now.standbyIn.reset();
        b.now.state    = State::standby;
        b.now.setpoint = {};
        b.tip(200);
        auto const t = b.run(6s);
        check(t.contains("hot") && t.contains("200"), "hot");
        check(b.last.shown.led == Led::hot, "red, breathing");
        b.tip(35);
        b.run(4s);
        check(b.text() == "OFF" && b.last.shown.led == Led::off, "cold: dark");
        check(b.sounds.size() == 1, "one tone in all");
        // in its stand nobody is waiting for it
        Bench c{};
        c.soldering();
        c.now.state     = State::sleep;
        c.now.standbyIn = 31s;
        c.run(5s);
        check(c.sounds.empty(), "no tone from the stand");
    }

    testCase("the 1 h switch-off: 5 min and 1 min before, then hot as long as it can be");
    {
        Bench b{};
        b.soldering();
        b.now.endIn = 5min + 1s;
        auto t      = b.run(2s);
        check(t.contains(" 5n") && b.only(Sound::endSoon), "5 min");
        b.run(5s);
        check(b.text() == "320", "for 3 s");
        b.now.endIn = 1min + 1s;
        t           = b.run(2s);
        check(t.contains(" 1n") && b.sounds.size() == 2, "1 min");
        b.now.endIn   = 100ms;
        b.now.reading = false;
        b.sounds.clear();
        b.run(1s);
        check(b.run(1min) == std::set<std::string>{"hot", "OFF"}, "hot, off");
        check(b.last.shown.led == Led::hot && b.only(Sound::failed), "one alarm, not for ever");
        b.now.endIn = 0ms;
        b.run(15min);
        check(b.text() == "OFF" && b.last.shown.led == Led::ended, "later: only off");
    }

    testCase("nothing plugged in: its open input is no hot tip, also after the switch-off");
    {
        Bench b{};
        b.now.socket = Socket::empty;
        b.tip(360);
        b.run(5s);
        b.now.endIn   = 0ms;
        b.now.reading = false;
        check(b.run(10s) == std::set<std::string>{"OFF"}, "only off");
    }

    testCase("faults: held ones say so once, latched ones three times");
    {
        Bench b{};
        b.soldering();
        b.now.fault = TipFault::secondTool;
        b.run(10s);
        check(b.text() == "E11" && b.last.shown.blink && b.last.shown.led == Led::warning, "Er11");
        check(b.only(Sound::held), "one tone");
        b.now.fault = TipFault::none;
        b.run(2s);
        check(b.last.shown.led == Led::ready, "back by itself");
        b.sounds.clear();
        b.now.fault = TipFault::slowRise;
        b.now.state = State::shutdown;
        b.run(60s);
        check(b.text() == "Er2" && b.last.shown.led == Led::failed, "Er2");
        check(b.sounds == std::vector{Sound::failed, Sound::failed, Sound::failed}, "three times");
    }

    testCase("J9: nothing said until it is known what it is; one arm missing is named");
    {
        Bench b{};
        b.now.selected = Protocol::tweezers;
        b.now.state    = State::solder;
        b.now.socket   = Socket::tool;
        b.now.armB     = Socket::tool;
        b.run(1s);
        check(b.sounds.empty() && b.text() == "---", "not known yet");
        b.now.type = Cartridge::Type::c120;
        b.step();
        check(b.text() == "CH3" && b.only(Sound::found), "found");
        check(b.run(3s).contains("120"), "tweezers");
        std::set<unsigned> points;
        for(int i = 0; i != 20; ++i) {
            b.step();
            points.insert(b.last.shown.points);
        }
        check(points == std::set<unsigned>{0, 4}, "their point blinks");
        b.now.type  = Cartridge::Type::unknown;
        b.now.armB  = Socket::empty;
        b.now.fault = TipFault::jumping;
        b.run(2s);
        check(b.text() != "E-b", "not at once: a plug takes its time");
        b.run(2s);
        check(b.text() == "E-b" && b.last.shown.led == Led::warning, "arm B");
        b.now.armB   = Socket::tool;
        b.now.socket = Socket::empty;
        b.run(1s);
        check(b.text() == "E-A", "arm A");
        b.now.armB = Socket::empty;
        b.run(1s);
        check(b.text() == "---", "both: nothing plugged in");
    }

    testCase("the transformer too hot");
    {
        Bench b{};
        b.soldering();
        b.now.transformerHot = true;
        check(b.run(4s) == std::set<std::string>{"320", "trA"}, "said in turn");
        check(b.last.shown.led == Led::warning, "a warning");
    }

    testCase("the lights: steady is settled, moving is not; no two alike");
    {
        std::vector<Front::Light> seen;
        for(std::size_t i = 0; i != Front::leds; ++i) {
            auto const l = Front::light(static_cast<Led>(i));
            check(std::ranges::find(seen, l) == seen.end(), "its own look");
            seen.push_back(l);
            check(l.on <= l.period && l.rise <= l.on, "the rise is in the on time");
            check(l.on + l.fall <= l.period, "dark again before the next one");
            check(l.r <= 10 && l.g <= 10 && l.b <= 10, "not glaring");
        }
        check(Front::light(Led::ready).period == 0ms && Front::light(Led::sleep).period == 0ms,
              "settled");
        check(Front::light(Led::heating).period != 0ms && Front::light(Led::hot).period != 0ms,
              "moving");
    }

    testCase("the player: notes in their time, silence at the end, a newer tune wins");
    {
        Player p{};
        check(!p.turn(0ms), "silent");
        p.play(Sound::failed, 0ms);
        int  on    = 0;
        Ms   sound = 0ms;
        Ms   since = 0ms;
        bool high  = false;
        for(Ms t = 0ms; t < 3s; t += 1ms) {
            if(auto const pitch = p.turn(t)) {
                if(high) { sound += t - since; }
                high  = *pitch != Front::Hertz{};
                since = t;
                on += high ? 1 : 0;
            }
        }
        check(on == 3 && !high && sound == 750ms, "three of 250 ms, then silence");
        p.play(Sound::failed, 4s);
        check(p.turn(4s).has_value(), "sounds");
        p.play(Sound::ready, 4100ms);
        check(p.turn(4100ms) == Front::Detail::high, "the newer one at once");
        check(p.turn(4180ms) == Front::Hertz{}, "and ends");
        check(!p.turn(10s), "for good");
    }
    return Test::finish();
}
