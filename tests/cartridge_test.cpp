// Which cartridge the station takes a heater current for, and when it goes to 48 V and back (src/Cartridge.hpp).
#include "Cartridge.hpp"

#include "Check.hpp"

#include <cstdint>

namespace {

using Cartridge::milliAmps;
using Cartridge::Selector;
using Cartridge::Type;

/// Heated half-cycles of `mA` until the type changed, 10 at most.
int feed(Selector&    s,
         std::int32_t mA) {
    for(int i = 1; i <= 10; ++i) {
        s.crossing(false);
        if(s.peak(milliAmps(mA))) { return i; }
    }
    return 0;
}

/// The changeover and its dead time done.
void settle(Selector& s) {
    for(int i = 0; i < 5; ++i) { s.crossing(false); }
}

Selector c470At48() {
    Selector s{};
    feed(s, 5'920);
    settle(s);
    return s;
}

void naming() {
    Test::testCase("the five measured cartridges, +-10 % of mains");

    struct Measured {
        std::int32_t mA;
        Type         type;
    };

    for(auto const m :
        {
          Measured{ 5'920, Type::c470},
          Measured{ 5'140, Type::c470},
          Measured{12'140, Type::c245},
          Measured{10'350, Type::c245},
          Measured{11'470, Type::c245}
    })
    {
        for(std::int32_t const percent : {90, 100, 110}) {
            Selector s{};
            Test::check(feed(s, m.mA * percent / 100) == 3, "named at the third half-cycle");
            Test::check(s.type == m.type, "the right one");
        }
    }

    Test::testCase("one odd half-cycle names nothing");
    Selector s{};
    for(int i = 0; i < 20; ++i) {
        s.peak(milliAmps(i % 3 == 2 ? 11'000 : 5'500));
        Test::check(s.type == Type::unknown, "still unknown");
    }
    Test::check(feed(s, 2'000) == 0 && s.type == Type::unknown, "too little current for either");
}

void changeover() {
    Test::testCase("48 V only for a C470, only with the heater off, no heat until it settled");
    Selector s{};
    Test::check(feed(s, 5'500) == 3 && !s.on48() && !s.mayHeat(),
                "named: no heat before the changeover");
    Test::check(!s.crossing(true) && !s.on48(), "not while the heater is on");
    Test::check(s.crossing(false) && s.on48() && !s.mayHeat(), "at the crossing");
    Test::check(!s.crossing(false) && !s.mayHeat(), "one half-cycle later: not yet");
    Test::check(!s.crossing(false) && s.mayHeat(), "two later: heat");
    Test::check(feed(s, 11'800) == 0 && s.on48(), "a C470's current at 48 V stays");

    Test::testCase("pulled or a fault: 24 V");
    Test::check(s.drop() && s.type == Type::unknown && !s.mayHeat(),
                "dropped, no heat at 48 V any more");
    Test::check(s.crossing(false) && !s.on48(), "24 V at the next crossing");
    Test::check(!s.drop(), "nothing left to drop");

    Test::testCase("a current no C470 draws at 48 V: 24 V, and no second try before it was pulled");
    auto t = c470At48();
    Test::check(t.on48() && t.peak(milliAmps(13'000)), "one half-cycle is enough");
    Test::check(t.overCurrents == 1 && t.type == Type::unknown && !t.mayHeat(), "unknown");
    settle(t);
    Test::check(!t.on48() && t.mayHeat(), "24 V");
    Test::check(feed(t, 5'500) == 0 && t.type == Type::unknown, "refused");
    Test::check(feed(t, 11'000) == 3 && t.type == Type::c245, "a C245 is still named");
    t.drop();
    Test::check(feed(t, 5'500) == 3 && t.type == Type::c470, "after a pull it may");
}

struct Gains {
    std::int32_t kp, ki, kd, tau, outMin, outMax;
};

void gains() {
    Test::testCase("no heat stays no heat for every cartridge");
    for(auto const t : {Type::unknown, Type::c245, Type::c470}) {
        auto const g = Cartridge::gainsFor(Gains{0, 0, 0, 400, 0, 1000}, t);
        Test::check(g.kp == 0 && g.ki == 0 && g.kd == 0, "0 stays 0");
    }
    auto const g = Cartridge::gainsFor(Gains{300, 50, 100, 400, 0, 1000}, Type::c470);
    Test::check(g.outMax == 650 && g.kp > 300 && g.tau == 400, "a C470's power is limited");
}

}   // namespace

int main() {
    naming();
    changeover();
    gains();
    return Test::finish();
}
