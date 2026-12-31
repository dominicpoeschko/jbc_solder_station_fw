// jbc_tui's model (tui/Model.hpp: the debug page's hand control too), what a fault can mean (tui/Suspects.hpp), the
// frame pacer (tui/Pacer.hpp), its graphs (tui/Plot.hpp) and the host's frame reader (host/Frames.hpp): no RTXUI, no
// sockets, and the time only what the test hands in.
#include "Check.hpp"
#include "Frames.hpp"
#include "Model.hpp"
#include "Pacer.hpp"
#include "Plot.hpp"
#include "Suspects.hpp"

#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iterator>
#include <string>
#include <system_error>

namespace {
using namespace std::chrono_literals;

Tui::TimePoint at(std::chrono::milliseconds ms) { return Tui::TimePoint{} + ms; }

Protocol::DeciDegC deci(int v) { return {static_cast<std::int16_t>(v), Protocol::deciDegC}; }

Protocol::Status status(std::uint32_t uptimeMs,
                        std::uint8_t  flags = 0) {
    Protocol::Status s{};
    s.state  = Protocol::State::solder;
    s.uptime = Protocol::Uptime{uptimeMs};
    s.flags  = flags;
    return s;
}

Protocol::Telemetry telemetry(std::int16_t tipDeciC,
                              std::int16_t setDeciC,
                              std::uint8_t heated) {
    Protocol::Telemetry t{};
    t.tip          = deci(tipDeciC);
    t.tipMin       = deci(tipDeciC);
    t.tipMax       = deci(tipDeciC);
    t.setpoint     = deci(setDeciC);
    t.halfCycles   = 10;
    t.heatedCycles = heated;
    return t;
}

bool near(double a,
          double b) {
    return std::abs(a - b) < 1e-9;
}

Protocol::MilliAmps16 mA(int v) {
    return Protocol::MilliAmps16{static_cast<std::int16_t>(v),
                                 Protocol::si::milli<Protocol::si::ampere>};
}

Protocol::OffCurrent off(int meanMa,
                         int extremeMa,
                         int halfCycles = 50) {
    return Protocol::OffCurrent{.mean       = mA(meanMa),
                                .extreme    = mA(extremeMa),
                                .halfCycles = static_cast<std::uint8_t>(halfCycles)};
}

Protocol::Diagnostics diagnostics(Protocol::OffCurrent                 positive,
                                  Protocol::OffCurrent                 negative,
                                  std::optional<Protocol::StuckSwitch> stuck = std::nullopt) {
    Protocol::Diagnostics d{};
    d.offCurrent = {positive, negative};
    d.stuck      = stuck;
    return d;
}

Protocol::StuckSwitch stuckOn(int           currentMa,
                              bool          positive,
                              unsigned      runPositive,
                              unsigned      runNegative,
                              std::uint16_t outputs) {
    return Protocol::StuckSwitch{.current     = mA(currentMa),
                                 .positive    = positive,
                                 .runPositive = static_cast<std::uint8_t>(runPositive),
                                 .runNegative = static_cast<std::uint8_t>(runNegative),
                                 .outputs     = outputs,
                                 .forced      = 0};
}

/// A model with a live link and a Status (`flags`, `outputs`, `forced`, `fault`) at `t`.
void live(Tui::Model&    m,
          Tui::TimePoint t,
          std::uint8_t   flags   = 0,
          std::uint16_t  outputs = Protocol::idleOutputs(1),
          std::uint16_t  forced  = 0,
          std::uint8_t   fault   = 0,
          std::uint32_t  uptime  = 10'000) {
    Protocol::Status s{};
    s.state    = Protocol::State::solder;
    s.uptime   = Protocol::Uptime{uptime};
    s.flags    = flags;
    s.outputs  = outputs;
    s.forced   = forced;
    s.tipFault = fault;
    m.apply(Protocol::Report{s}, t);
}

/// tipComSw ON: two clicks (the first arms - it heats the tip), the second's ForceOutputs.
std::optional<Protocol::ForceOutputs> tipComSwOn(Tui::Model&    m,
                                                 Tui::TimePoint t) {
    static_cast<void>(m.handToggle(Tui::HandControl::tipComSwIndex, t));
    return m.handToggle(Tui::HandControl::tipComSwIndex, t);
}

bool joined(Tui::Suspects const& s,
            std::string_view     what) {
    for(auto const& l : s.lines) {
        if(l.contains(what)) { return true; }
    }
    return false;
}

std::size_t count(std::string const& text,
                  std::string const& what) {
    std::size_t n = 0;
    for(auto p = text.find(what); p != std::string::npos; p = text.find(what, p + what.size())) {
        ++n;
    }
    return n;
}
}   // namespace

int main() {
    Test::testCase("fixed-point text");
    Test::check(Tui::formatFixed(300, 3) == "0.300", "0.300");
    Test::check(Tui::formatFixed(-5, 1) == "-0.5", "-0.5");
    Test::check(Tui::formatFixed(3204, 1) == "320.4", "320.4");
    Test::check(Tui::formatFixed(700, 0) == "700", "700");
    Test::check(Tui::parseFixed("0.4", 3) == 400, "0.4 -> 400");
    Test::check(Tui::parseFixed(" 12 ", 0) == 12, "spaces");
    Test::check(Tui::parseFixed("-1.25", 2) == -125, "negative");
    Test::check(!Tui::parseFixed("0.0001", 3), "too many places");
    Test::check(!Tui::parseFixed("1e3", 0), "no exponent");
    Test::check(!Tui::parseFixed("", 0), "empty");
    Test::check(!Tui::parseFixed("99999999999", 0), "too long");

    Test::testCase("link states");
    {
        Tui::Model m;
        Test::check(m.link(at(0ms)) == Tui::LinkState::missing, "missing at first");
        m.linkRefused("x.sock");
        Test::check(m.link(at(0ms)) == Tui::LinkState::refused, "refused");
        m.linkUp("x.sock", at(1'000ms));
        Test::check(m.link(at(1'500ms)) == Tui::LinkState::waiting, "waiting");
        Test::check(m.link(at(4'500ms)) == Tui::LinkState::silent, "silent without a first report");
        m.apply(Protocol::Report{status(10)}, at(4'600ms));
        Test::check(m.link(at(5'000ms)) == Tui::LinkState::live, "live");
        Test::check(m.link(at(7'700ms)) == Tui::LinkState::silent, "silent after Silence");
        Test::check(m.path() == "x.sock", "path kept");
    }

    Test::testCase("a station reset: uptime goes back");
    {
        Tui::Model m;
        m.apply(Protocol::Report{telemetry(3000, 3200, 5)}, at(0ms));
        m.apply(Protocol::Report{status(50'000)}, at(0ms));
        m.apply(Protocol::Report{status(51'000)}, at(1'000ms));
        Test::check(m.resets() == 0, "no reset while it grows");
        m.apply(Protocol::Report{status(200)}, at(2'000ms));
        Test::check(m.resets() == 1 && m.lastReset() == at(2'000ms), "reset seen");
        Test::check(m.history().empty(), "history starts again");
    }

    Test::testCase("latched");
    {
        Tui::Model m;
        Test::check(!m.latched(), "not before a status");
        m.apply(Protocol::Report{status(1, Protocol::Flag::latched)}, at(0ms));
        Test::check(m.latched(), "latched flag");
    }

    Test::testCase("history is bounded");
    {
        Tui::Model m;
        for(std::size_t i = 0; i < Tui::historyLength + 50; ++i) {
            m.apply(Protocol::Report{telemetry(static_cast<std::int16_t>(i), 0, 0)}, at(0ms));
        }
        Test::check(m.history().size() == Tui::historyLength, "capped");
        Test::check(m.history().front().tip == deci(50), "oldest dropped first");
    }

    Test::testCase("the editor");
    {
        Tui::Model m;
        Test::check(!m.step(1), "nothing to step before the station's tunables");
        m.apply(
          Protocol::Report{
            Protocol::Tunables{Remote::defaults(), Remote::defaults()}
        },
          at(0ms));
        Test::check(m.unsavedCount() == 0, "all stored");
        auto c = m.step(1);
        Test::check(c && c->value == Remote::tunable<Remote::solder>(Protocol::degC(325)),
                    "solder +5");
        c = m.step(-1000);
        Test::check(
          c && c->value == Remote::tunable<Remote::solder>(Remote::info<Remote::solder>().min),
          "clamped low");
        m.select(-1);
        Test::check(m.selected() == Remote::count - 1, "wraps upward");
        m.select(1);
        m.select(2);
        Test::check(m.selected() == Remote::kp, "kp");
        c = m.typed("0.45");
        Test::check(c
                      && c->value
                           == Remote::tunable<Remote::kp>(
                             Protocol::Kp{std::uint16_t{450}, Protocol::milliOf<Protocol::perDegC>})
                      && m.entryError().empty(),
                    "typed 0.45");
        Test::check(m.answer() == "sent: kp = 0.450", "sent shown");
        Test::check(!m.typed("9"), "out of range refused");
        Test::check(!m.entryError().empty(), "says why");
        Test::check(!m.typed("abc"), "not a number");

        // the Ack names the command; an old or the link's own (seq 0) is ignored
        m.apply(
          Protocol::Report{
            Protocol::Ack{0, Protocol::Ack::Code::refused}
        },
          at(0ms));
        Test::check(m.answer() == "sent: kp = 0.450", "seq 0 ignored");
        m.apply(
          Protocol::Report{
            Protocol::Ack{static_cast<std::uint16_t>(c ? c->seq - 1 : 0), Protocol::Ack::Code::ok}
        },
          at(0ms));
        Test::check(m.answer() == "sent: kp = 0.450", "an older seq ignored");
        auto const d = m.toDefault();
        Test::check(d.has_value(), "a default to send");
        m.apply(
          Protocol::Report{
            Protocol::Ack{d.value_or(Protocol::SetTunable{}).seq, Protocol::Ack::Code::refused}
        },
          at(0ms));
        Test::check(m.answer() == "kp = 0.300: refused (latched)" && m.answerBad(),
                    "refused shown");
    }

    Test::testCase("unsaved tunables");
    {
        Tui::Model m;
        Test::check(!m.unsaved(0) && m.unsavedCount() == 0, "nothing known yet");
        auto inUse = Remote::defaults();
        inUse.kd   = Protocol::Kd{std::uint16_t{900}, Protocol::milliOf<Protocol::secondPerDegC>};
        m.apply(
          Protocol::Report{
            Protocol::Tunables{inUse, Remote::defaults()}
        },
          at(0ms));
        Test::check(m.unsaved(Remote::kd) && !m.unsaved(Remote::kp) && m.unsavedCount() == 1,
                    "kd unsaved");
        auto const s = m.store();
        Test::check(m.answer() == "sent: store every tunable", "store sent");
        m.apply(
          Protocol::Report{
            Protocol::Ack{s.seq, Protocol::Ack::Code::storePending}
        },
          at(0ms));
        Test::check(m.answerBad() && m.answer().contains("retried"), "pending shown as a problem");
        m.apply(
          Protocol::Report{
            Protocol::Tunables{inUse, inUse}
        },
          at(0ms));
        Test::check(m.unsavedCount() == 0, "stored now");
    }

    Test::testCase("defaults into the flash: reset, then store, the store's answer shown");
    {
        Tui::Model m;
        auto const r = m.defaults();
        Test::check(m.answer().starts_with("sent: every tunable"), "defaults sent");
        auto const  both  = m.defaultsToFlash();
        auto const* reset = std::get_if<Protocol::ResetTunables>(both.data());
        auto const* store = std::get_if<Protocol::StoreTunables>(std::next(both.data()));
        Test::check(reset != nullptr && store != nullptr, "reset first, then store");
        if(reset != nullptr && store != nullptr) {
            Test::check(reset->seq != r.seq && store->seq != reset->seq, "new seqs");
            m.apply(
              Protocol::Report{
                Protocol::Ack{reset->seq, Protocol::Ack::Code::ok}
            },
              at(0ms));
            Test::check(m.answer() == "sent: defaults stored (all but the solder temp)",
                        "the reset's Ack is not the answer");
            m.apply(
              Protocol::Report{
                Protocol::Ack{store->seq, Protocol::Ack::Code::ok}
            },
              at(0ms));
            Test::check(m.answer() == "defaults stored (all but the solder temp): ok",
                        "the store's is");
        }
    }

    Test::testCase("dump lines");
    {
        auto const t = Tui::Model::dumpLine(Protocol::Report{telemetry(3204, 3200, 7)});
        Test::check(t.starts_with("telemetry tip=320.4 ") && t.contains("set=320.0")
                      && t.contains("heated=7/10") && !t.contains("tipB"),
                    t.c_str());
        auto two     = telemetry(3204, 3200, 7);
        two.armB     = Protocol::ArmB{.tip = deci(3187), .pid = two.pid, .current = {}};
        auto const b = Tui::Model::dumpLine(Protocol::Report{two});
        Test::check(b.contains(" tipB=318.7 pidB="), b.c_str());
        auto const v = Tui::Model::dumpLine(Protocol::Report{
          Protocol::Tunables{Remote::defaults(), Remote::defaults()}
        });
        Test::check(v.contains("kp=0.300") && v.contains("solder temp=320")
                      && v.contains("unsaved=-"),
                    v.c_str());
        auto inUse    = Remote::defaults();
        inUse.kp      = Protocol::Kp{std::uint16_t{450}, Protocol::milliOf<Protocol::perDegC>};
        inUse.standby = Protocol::Seconds16{60};
        auto const u  = Tui::Model::dumpLine(Protocol::Report{
          Protocol::Tunables{inUse, Remote::defaults()}
        });
        Test::check(u.contains("unsaved=kp,standby after"), u.c_str());
        Protocol::Diagnostics d{};
        d.transformer = std::nullopt;
        auto const dl = Tui::Model::dumpLine(Protocol::Report{d});
        Test::check(dl.contains("trafo=-"), dl.c_str());
        Protocol::Status st{};
        st.forced     = Protocol::tipComSw;
        st.outputs    = Protocol::tipComSw | Protocol::tip1Sw | Protocol::tip1TcSw;
        auto const sl = Tui::Model::dumpLine(Protocol::Report{st});
        Test::check(sl.contains("forced=tipComSw out=tipComSw,tip1Sw,tip1TcSw"), sl.c_str());
        Test::check(
          Tui::Model::dumpLine(Protocol::Report{Protocol::Status{}}).contains("forced=- out=-"),
          "none: -");
    }

    Test::testCase("force= arguments");
    {
        auto const f = Tui::parseForce("tip1Sw:0,tipComSw:1@3000", 7);
        Test::check(f && f->seq == 7 && f->mask == (Protocol::tip1Sw | Protocol::tipComSw)
                      && f->values == Protocol::tipComSw && f->hold == Protocol::Millis16{3000},
                    "names, levels, hold");
        auto const d = Tui::parseForce("sleepSw:1", 8);
        Test::check(d && d->mask == Protocol::sleepSw && d->hold == Protocol::Millis16{2000},
                    "hold 2000 ms by default");
        auto const r = Tui::parseForce("release", 9);
        Test::check(r && r->mask == 0, "release: mask 0");
        Test::check(!Tui::parseForce("tip9Sw:1", 1), "an unknown name");
        Test::check(!Tui::parseForce("tip1Sw:2", 1), "a level other than 0/1");
        Test::check(!Tui::parseForce("tip1Sw", 1), "no level");
        Test::check(!Tui::parseForce("tip1Sw:1@x", 1), "a bad hold");
        Test::check(!Tui::parseForce("", 1), "nothing");
    }

    Test::testCase("cal= arguments: default, raw, two points in the station's rounding");
    {
        std::string why;
        auto const  d = Tui::parseCalibration("default", 300, why);
        Test::check(d && d->seq == 300 && d->calibration == TipReading::defaultCalibration,
                    "default");
        auto const r = Tui::parseCalibration("raw:1000,-20000", 301, why);
        Test::check(
          r && r->calibration.perCount.numerical_value_in(TipReading::centiDegCQ15) == 1'000
            && r->calibration.offset.numerical_value_in(TipReading::centiDegC) == -20'000
            && !TipReading::valid(r->calibration),
          "raw: as typed, out of range left to the station");
        auto const p = Tui::parseCalibration("22000@250,30000@350", 302, why);
        Test::check(p.has_value(), why.c_str());
        if(p) {
            auto const& c = p->calibration;
            Test::check(c.perCount.numerical_value_in(TipReading::centiDegCQ15) == 40'960,
                        "100 °C over 8000 counts: 1.25 centidegrees a count");
            Test::check(TipReading::temperature(22'000, c) == TipReading::degrees(250)
                          && TipReading::temperature(30'000, c) == TipReading::degrees(350),
                        "both points read their temperatures");
        }
        auto const q = Tui::parseCalibration("30000@350.5,22000@250.25", 303, why);
        Test::check(
          q && TipReading::temperature(30'000, q->calibration) == TipReading::centi(35'050),
          "points in either order, decimals: the first exact");
        Test::check(!Tui::parseCalibration("22000@250,22000@350", 1, why), "the same count twice");
        Test::check(!Tui::parseCalibration("1000@250,2000@350", 1, why) && why.contains("outside"),
                    "a gain past the limits: refused here, with why");
        Test::check(!Tui::parseCalibration("raw:70000,0", 1, why), "raw past 16 bits");
        Test::check(!Tui::parseCalibration("22000", 1, why), "one point");
        Test::check(!Tui::parseCalibration("x@1,y@2", 1, why), "not numbers");
    }

    Test::testCase("the calibration report: kept, dumped, outOfRange is a bad answer");
    {
        Tui::Model m;
        m.linkUp("sock", at(0ms));
        Test::check(!m.calibration(), "none before the station says");
        Protocol::TipCalibration const c{.value      = TipReading::defaultCalibration,
                                         .calibrated = false,
                                         .pending    = false};
        m.apply(Protocol::Report{c}, at(1ms));
        Test::check(m.calibration() && m.calibration()->value == TipReading::defaultCalibration,
                    "kept");
        auto const line = Tui::Model::dumpLine(Protocol::Report{c});
        Test::check(line
                      == "calibration perCountQ15=36536 (0.0111499 °C/count) offset=0.00 °C "
                         "calibrated=0 pending=0",
                    line.c_str());
        auto const seq = m.nextSeq("calibration");
        m.apply(
          Protocol::Report{
            Protocol::Ack{seq, Protocol::Ack::Code::outOfRange}
        },
          at(2ms));
        Test::check(m.answerBad() && m.answer() == "calibration: out of range, nothing changed",
                    m.answer().c_str());
    }

    Test::testCase(
      "hand control: a toggle forces the other level than idle, sends it all, hold 2 s");
    {
        Tui::Model m;
        m.linkUp("x.sock", at(0ms));
        live(m, at(0ms));
        auto const com = Protocol::tipComSw;
        // tipComSw: idle low -> forced high, which heats: the first click arms, the second sends
        Test::check(!m.handToggle(0, at(90ms)) && m.hand().armedFor(0)
                      && m.outputRow(0).askedText == "click: heat!",
                    "tipComSw ON takes two clicks");
        Test::check(m.handAnswer().starts_with("tipComSw: click again"), m.handAnswer().c_str());
        auto const c = m.handToggle(0, at(100ms));
        Test::check(c && c->mask == com && c->values == com && c->hold == Protocol::Millis16{2000},
                    "tipComSw ON");
        Test::check(m.handAnswer() == "sent: tipComSw ON", m.handAnswer().c_str());
        auto const t
          = m.handToggle(1, at(200ms));   // tip1Sw: idle high -> forced low, tipComSw still in it
        Test::check(t && t->mask == (com | Protocol::tip1Sw) && t->values == com,
                    "every forced bit in each command");
        auto const back = m.handToggle(0, at(300ms));   // forced high -> low: no confirm
        Test::check(back && back->values == 0 && back->mask == (com | Protocol::tip1Sw),
                    "then the other level");
        auto const f = m.handFree(1, at(400ms));
        Test::check(f && f->mask == com && f->values == 0, "free: back to the station's");
        Test::check(!m.handFree(1, at(500ms)), "free of one not forced: nothing");
        Test::check(m.hand().asked(0) == Tui::Asked::low
                      && m.hand().asked(1) == Tui::Asked::station,
                    "asked");
        Test::check(c && t && c->seq != t->seq, "a new seq each");
    }

    Test::testCase("hand control: the keepalive every second while forced, nothing without");
    {
        Tui::Model m;
        m.linkUp("x.sock", at(0ms));
        live(m, at(0ms));
        Test::check(!m.handDue(at(5'000ms)), "nothing forced: no keepalive");
        auto const first = m.handToggle(2, at(1'000ms));   // tip2Sw: no confirm
        // reports keep the link live
        live(m, at(1'400ms));
        Test::check(!m.handDue(at(1'500ms)), "not before the second");
        auto const k1 = m.handDue(at(2'000ms));
        Test::check(k1 && first && k1->mask == first->mask && k1->values == first->values
                      && k1->hold == Protocol::Millis16{2000} && k1->seq != first->seq,
                    "the same ForceOutputs after 1 s");
        Test::check(!m.handDue(at(2'500ms)), "not again within the second");
        live(m, at(2'600ms));
        Test::check(m.handDue(at(3'000ms)).has_value(), "again after the next");
        Test::check(m.kept() == 2, "counted");
        // the hold outlasts the gap between two keepalives: 2 s against 1 s
        Test::check(Tui::HandControl::hold > Tui::HandControl::every, "the hold outlasts the gap");
        // the link goes quiet: the keepalive stops (the station releases by itself)
        Test::check(!m.handDue(at(7'000ms)) && !m.hand().forcing(), "silent link: stopped");
        Test::check(m.handAnswerBad() && m.handAnswer().contains("not live"),
                    m.handAnswer().c_str());
    }

    Test::testCase("hand control: leaving and quitting release everything (mask 0)");
    {
        Tui::Model m;
        m.linkUp("x.sock", at(0ms));
        live(m, at(0ms));
        Test::check(!m.handRelease(at(10ms), "left the debug page"),
                    "nothing forced anywhere: nothing sent");
        static_cast<void>(m.handToggle(5, at(20ms)));   // select48V: armed only
        static_cast<void>(m.handToggle(7, at(30ms)));   // tip1TcSw off
        auto const r = m.handRelease(at(40ms), "left the debug page");
        Test::check(r && r->mask == 0 && r->values == 0, "mask 0");
        Test::check(!m.hand().forcing() && !m.handDue(at(5'000ms)), "no keepalive after it");
        Test::check(m.handAnswer() == "sent: release all (left the debug page)",
                    m.handAnswer().c_str());
        // the station still says something is forced (a --dump force= of another): released too, once a second
        live(m, at(2'000ms), 0, Protocol::idleOutputs(1), Protocol::sleepSw);
        auto const q = m.handRelease(at(2'100ms), "quit");
        Test::check(q && q->mask == 0, "the station's force released on quit");
        Test::check(!m.handRelease(at(2'200ms), "quit"), "not twice within the second");
    }

    Test::testCase("hand control: select48V high takes two clicks, any other action disarms");
    {
        Tui::Model m;
        m.linkUp("x.sock", at(0ms));
        live(m, at(0ms));
        auto const i = Tui::HandControl::select48VIndex;
        Test::check(Tui::outputNames[i] == "select48V", "the index");
        Test::check(!m.handToggle(i, at(10ms)) && m.hand().armed(), "the first click arms");
        Test::check(m.outputRow(i).armed && m.outputRow(i).askedText == "click: 48 V!",
                    "the button says so");
        m.disarm();
        Test::check(!m.hand().armed() && !m.handToggle(i, at(20ms)),
                    "disarmed: armed again, not sent");
        auto const c = m.handToggle(i, at(30ms));
        Test::check(c && c->mask == Protocol::select48V && c->values == Protocol::select48V,
                    "the second sends 48 V");
        auto const low = m.handToggle(i, at(40ms));
        Test::check(low && low->values == 0, "back to 24 V needs no confirm");
        static_cast<void>(m.handToggle(i, at(50ms)));   // arms again
        static_cast<void>(m.handToggle(2, at(60ms)));   // another output (tip2Sw)
        Test::check(!m.hand().armed() && m.hand().asked(i) == Tui::Asked::low,
                    "another toggle disarms, 48 V not sent");
    }

    Test::testCase("hand control: the readback shown, a mismatch marked");
    {
        Tui::Model m;
        m.linkUp("x.sock", at(0ms));
        auto const none = m.outputRow(0);
        Test::check(none.stationText == "-" && none.levelText == "-" && none.askedText == "station",
                    "before a Status");
        static_cast<void>(tipComSwOn(m, at(10ms)));
        live(m, at(20ms), 0, Protocol::idleOutputs(1), 0);   // not forced yet: the pin low
        auto const pending = m.outputRow(0);
        Test::check(pending.askedText == "ON" && pending.stationText == "own"
                      && pending.levelText == "low" && pending.mismatch,
                    "asked ON, pin low: marked");
        live(m, at(30ms), 0, Protocol::idleOutputs(1) | Protocol::tipComSw, Protocol::tipComSw);
        auto const taken = m.outputRow(0);
        Test::check(taken.stationText == "forced" && taken.levelText == "high" && !taken.mismatch,
                    "forced, high");
        auto const tip1 = m.outputRow(1);
        Test::check(tip1.askedText == "station" && tip1.stationText == "own"
                      && tip1.levelText == "high" && tip1.pin == "PA9"
                      && tip1.part.contains("TIP1_SW"),
                    "an output not asked: the station's level and its part");
    }

    Test::testCase("hand control: a refusal ends it and says why; a reset or a new link too");
    {
        Tui::Model m;
        m.linkUp("x.sock", at(0ms));
        live(m, at(0ms), Protocol::Flag::latched);
        auto const c = tipComSwOn(m, at(10ms));
        m.apply(
          Protocol::Report{
            Protocol::Ack{c ? c->seq : std::uint16_t{1}, Protocol::Ack::Code::refused}
        },
          at(20ms));
        Test::check(!m.hand().forcing() && m.handAnswerBad() && m.handAnswer().contains("latched"),
                    m.handAnswer().c_str());
        Test::check(!m.handDue(at(2'000ms)), "not sent again");
        live(m, at(30ms), Protocol::Flag::transformerHot);
        auto const d = tipComSwOn(m, at(40ms));
        m.apply(
          Protocol::Report{
            Protocol::Ack{d ? d->seq : std::uint16_t{1}, Protocol::Ack::Code::refused}
        },
          at(50ms));
        Test::check(m.handAnswer().contains("transformer"), m.handAnswer().c_str());
        auto const e = tipComSwOn(m, at(60ms));
        m.apply(
          Protocol::Report{
            Protocol::Ack{e ? e->seq : std::uint16_t{1}, Protocol::Ack::Code::ok}
        },
          at(70ms));
        Test::check(m.handAnswer() == "tipComSw ON: ok" && !m.handAnswerBad(),
                    m.handAnswer().c_str());
        // the tunables' answer is not touched by a hand Ack
        Test::check(m.answer().empty(), "the tunables' answer stays");
        live(m, at(80ms), 0, Protocol::idleOutputs(1), 0, 0, 5);   // uptime back: a reset
        Test::check(!m.hand().forcing() && m.handAnswer().contains("reset"),
                    m.handAnswer().c_str());
        static_cast<void>(tipComSwOn(m, at(90ms)));
        m.linkUp("x.sock", at(100ms));
        Test::check(!m.hand().forcing(), "a new link: nothing forced again by itself");
        static_cast<void>(tipComSwOn(m, at(110ms)));
        m.handNotSent();
        Test::check(!m.hand().forcing() && m.handAnswer().contains("no link"),
                    "not sent: forgotten");
    }

    Test::testCase("the off current: its text, high at 500 mA (mean or extreme)");
    {
        Test::check(Tui::milliAmps(Tui::offCurrentLimit) == 500, "safetyConfig::noCurrent");
        Test::check(Tui::signedCurrent(mA(12)) == "+12 mA"
                      && Tui::signedCurrent(mA(-11'700)) == "-11.70 A",
                    Tui::signedCurrent(mA(-11'700)).c_str());
        Test::check(!Tui::offCurrentHigh(off(3, 17)) && Tui::offCurrentHigh(off(100, -500))
                      && Tui::offCurrentHigh(off(-600, -700))
                      && !Tui::offCurrentHigh(off(-600, -700, 0)),
                    "mean or extreme; none without a half-cycle");
        Test::check(Tui::offCurrentText(off(3, 17, 50)) == "+3 mA mean, extreme +17 mA (50)",
                    Tui::offCurrentText(off(3, 17, 50)).c_str());
        auto const zero = Tui::nominalCurrent(static_cast<std::uint16_t>(1.65 * 65520.0 / 2.5));
        Test::check(std::abs(Tui::milliAmps(zero)) <= 1, "the nominal zero reads 0");
        auto const line = Tui::Model::dumpLine(
          Protocol::Report{diagnostics(off(-11'700, -12'222),
                                       off(3, 9),
                                       stuckOn(-12'222, true, 3, 0, Protocol::idleOutputs(1)))});
        Test::check(line.contains(
                      "off=+-11700/-12222/50,-3/9/50 stuck=-12222@+:3/0 stuckOut=tip1Sw,tip1TcSw"),
                    line.c_str());
    }

    Test::testCase("suspects: Er9 names the FET from what it tripped on");
    {
        auto const er9 = [](Protocol::StuckSwitch s) {
            Protocol::Status st{};
            st.tipFault = 9;
            return Tui::suspects(st, diagnostics(off(0, 0), off(0, 0), s), std::nullopt);
        };
        auto const q10 = er9(stuckOn(-12'222, true, 3, 0, Protocol::tip1Sw | Protocol::tip1TcSw));
        Test::check(
          joined(q10, "COMMON_SW (Q9/Q10, driver U23): Q10 shorted (confirm: power off, J8 pulled"),
          "COMMON_SW, negative, one polarity: Q10");
        Test::check(joined(q10, "Er9")
                      && joined(q10, "tripped on -12.22 A in a positive half-cycle"),
                    "the trip");
        Test::check(joined(er9(stuckOn(9'000, false, 0, 3, Protocol::tip1Sw)), "Q9 shorted"),
                    "positive: Q9");
        Test::check(joined(er9(stuckOn(9'000, false, 0, 3, Protocol::tipComSw)),
                           "TIP1_SW (Q13/Q14, driver U25): Q13"),
                    "TIP1_SW positive: Q13");
        Test::check(joined(er9(stuckOn(-9'000, true, 3, 0, Protocol::tipComSw)), "Q14 shorted"),
                    "negative: Q14");
        Test::check(joined(er9(stuckOn(-9'000, true, 2, 3, Protocol::tip1Sw)),
                           "both FETs of COMMON_SW (Q9/Q10), or its driver (U23 VOM1271, U3 "
                           "TLC59211, the MCU pin PA10)"),
                    "both polarities: both FETs or the drive");
        Test::check(
          joined(er9(stuckOn(-9'000, true, 3, 0, 0)), "COMMON_SW and TIP1_SW both conduct"),
          "both open, still current");
        Protocol::Status st{};
        st.tipFault = 9;
        Test::check(
          joined(
            Tui::suspects(
              st,
              diagnostics(off(0, 0), off(0, 0), stuckOn(-12'222, true, 3, 0, Protocol::tipComSw)),
              std::nullopt,
              2),
            "TIP2_SW (Q3/Q4, driver U20): Q4"),
          "channel 2 selected: its own switch");
        auto const idle2 = Tui::suspects(
          st,
          diagnostics(off(0, 0), off(0, 0), stuckOn(-12'222, true, 3, 0, Protocol::idleOutputs(2))),
          std::nullopt,
          2);
        Test::check(joined(idle2, "COMMON_SW (Q9/Q10, driver U23): Q10"),
                    "channel 2 idle: the common switch");
        auto const generic = Tui::suspects(st, diagnostics(off(0, 0), off(0, 0)), std::nullopt);
        Test::check(joined(generic, "a switch that does not open"),
                    "Er9 without stuck: the generic text");
    }

    Test::testCase("suspects: the other faults, the live off current, nothing");
    {
        Protocol::Status st{};
        st.tipFault = 8;
        Test::check(
          joined(Tui::suspects(st, std::nullopt, std::nullopt), "U18 ACS725 / its supply"),
          "Er8");
        st.tipFault = 7;
        Test::check(joined(Tui::suspects(st, std::nullopt, std::nullopt), "fuse F3 / F4"), "Er7");
        st.tipFault     = 0;
        st.outputs      = Protocol::idleOutputs(1);
        auto const leak = Tui::suspects(st, diagnostics(off(-400, -800), off(2, 8)), std::nullopt);
        Test::check(joined(leak, "a switch is starting to leak, one FET") && joined(leak, "Q10"),
                    "one polarity at 0.8 A, no fault: COMMON_SW Q10 leaks");
        auto const both
          = Tui::suspects(st, diagnostics(off(-900, -1'000), off(900, 1'000)), std::nullopt);
        Test::check(joined(both, "both polarities") && joined(both, "both FETs of COMMON_SW"),
                    "both polarities");
        auto const quiet = Tui::suspects(st, diagnostics(off(1, 17), off(-1, -9)), std::nullopt);
        Test::check(quiet.lines.empty() && quiet.banner.empty(), "a few mA: nothing to suspect");
    }

    Test::testCase(
      "suspects: the backup fails - current after Er9's safe state, from the second Diagnostics "
      "on");
    {
        Tui::Model m;
        m.linkUp("x.sock", at(0ms));
        live(m, at(0ms), Protocol::Flag::tipNotHeating | Protocol::Flag::latched, 0, 0, 9);
        auto const tripped = diagnostics(off(-11'700, -12'200),
                                         off(2, 8),
                                         stuckOn(-12'200, true, 3, 0, Protocol::idleOutputs(1)));
        m.apply(Protocol::Report{tripped}, at(100ms));
        Test::check(!m.backupFail(), "the first still holds the half-cycles before the trip");
        m.apply(Protocol::Report{tripped}, at(1'100ms));
        Test::check(m.backupFail() && Tui::milliAmps(*m.backupFail()) == -11'700,
                    "the second: current goes on");
        auto const s = m.suspects();
        Test::check(s.banner.contains("Er9 and current still flows after the safe state")
                      && s.banner.contains("Q14 shorted")
                      && s.banner.contains("pull the tip, switch the station off"),
                    s.banner.c_str());
        Test::check(joined(s, "Q10 shorted"), "COMMON_SW named from the trip as well");
        m.apply(
          Protocol::Report{diagnostics(off(1, 5),
                                       off(2, 8),
                                       stuckOn(-12'200, true, 3, 0, Protocol::idleOutputs(1)))},
          at(2'100ms));
        Test::check(m.backupFail().has_value(), "kept once the tip is pulled");
        live(m, at(3'000ms), 0, Protocol::idleOutputs(1), 0, 0, 5);   // a reset
        Test::check(!m.backupFail(), "a reset forgets it");
        Tui::Model n;
        live(n, at(0ms), 0, 0, 0, 9);
        n.apply(
          Protocol::Report{diagnostics(off(1, 5),
                                       off(2, 8),
                                       stuckOn(-12'200, true, 3, 0, Protocol::idleOutputs(1)))},
          at(100ms));
        n.apply(
          Protocol::Report{diagnostics(off(1, 5),
                                       off(2, 8),
                                       stuckOn(-12'200, true, 3, 0, Protocol::idleOutputs(1)))},
          at(1'100ms));
        Test::check(!n.backupFail(), "the safe state stopped it: no banner");
    }

    Test::testCase("the frame pacer: one frame per interval, a request during one is the next");
    {
        Tui::Pacer p{std::chrono::milliseconds{33}};
        auto const t0 = Tui::Pacer::TimePoint{} + std::chrono::seconds{1};
        Test::check(p.request(), "the first request posts");
        Test::check(!p.request(), "the next ones join it");
        Test::check(p.delay(t0) == Tui::Pacer::Duration::zero(), "never drawn: now");
        p.begin(t0);
        Test::check(p.request(), "after begin: a new frame");
        Test::check(p.delay(t0 + std::chrono::milliseconds{10}) == std::chrono::milliseconds{23},
                    "waits the interval");
        Test::check(p.delay(t0 + std::chrono::milliseconds{40}) == Tui::Pacer::Duration::zero(),
                    "then draws");
        p.drewFor(t0 + std::chrono::milliseconds{50});
        Test::check(p.delay(t0 + std::chrono::milliseconds{60}) == std::chrono::milliseconds{23},
                    "input counts as one");
    }

    Test::testCase("the screen's quantities, formatted by mp-units and <chrono>");
    {
        Test::check(Tui::shown(Protocol::DeciDegC{std::int16_t{3124}, Protocol::deciDegC})
                      == "312.4 ℃",
                    "0.1 °C");
        Test::check(Tui::shown(Protocol::DeciDegC{std::int16_t{-5}, Protocol::deciDegC})
                      == "-0.5 ℃",
                    "below 0");
        Test::check(Tui::shown(Protocol::degC(320)) == "320 ℃", "whole degrees");
        Test::check(Tui::shown(TipReading::defaultCalibration.perCount) == "0.0111499 ℃",
                    "the default gain a count");
        Test::check(Tui::shown(TipReading::Offset{std::int16_t{-125}, TipReading::centiDegC})
                      == "-1.25 ℃",
                    "an offset");
        Test::check(Tui::shown(Protocol::Micros32{850}) == "850us", "a duration");
        Test::check(Tui::wholeDegrees(Protocol::degC(320)) == 320U, "--dump's number");
    }

    Test::testCase("the chart");
    {
        std::deque<Tui::Sample> h;
        for(int i = 0; i < 100; ++i) {
            h.push_back(Tui::Sample{.tip          = deci(2000 + static_cast<int>(i) * 10),
                                    .tipMin       = deci(0),
                                    .tipMax       = deci(0),
                                    .setpoint     = deci(3000),
                                    .pid          = {},
                                    .halfCycles   = 10,
                                    .heatedCycles = 10});
        }
        auto const c = Tui::temperatureChart(h, 100, 46, 8);
        Test::check(c.rows.size() == 8, "height");
        Test::check(near(c.low, 200) && near(c.high, 300), "range from the data, on round ticks");
        bool        widthsOk = true;
        std::size_t tipCells = 0;
        for(auto const& row : c.rows) {
            std::size_t cells = 0;
            for(auto const& run : row.runs) {
                // a braille glyph is 3 bytes of UTF-8, a blank 1
                for(std::size_t i = 0; i < run.text.size();) {
                    i += static_cast<unsigned char>(run.text[i]) >= 0x80 ? 3U : 1U;
                    ++cells;
                }
                if(run.style == "tip") { tipCells += run.text.size() / 3; }
            }
            widthsOk = widthsOk && cells == 40;
        }
        Test::check(widthsOk, "every row 40 cells");
        Test::check(tipCells >= 40, "a rising line touches every column");
        Test::check(c.rows.front().axis.contains("300"), "top label");
        Test::check(c.rows.back().axis.contains("200"), "bottom label");

        auto const shortHistory
          = Tui::temperatureChart(std::deque<Tui::Sample>(h.end() - 10, h.end()), 100, 46, 8);
        Test::check(shortHistory.rows.front().runs.front().style.empty(),
                    "a short history draws at the right only");

        auto const empty = Tui::temperatureChart({}, 100, 46, 8);
        Test::check(empty.rows.size() == 8 && near(empty.low, 0) && near(empty.high, 400),
                    "empty: 0..400");
    }

    Test::testCase("nice ticks");
    Test::check(near(Tui::niceStep(220, 8), 50), "220 over 8: 50");
    Test::check(near(Tui::niceStep(20, 2), 10), "20 over 2: 10");
    Test::check(near(Tui::niceStep(7, 4), 2), "7 over 4: 2");

    Test::testCase("tick labels on round values, a setpoint step joined");
    {
        std::deque<Tui::Sample> h;
        for(int i = 0; i < 100; ++i) {
            h.push_back(Tui::Sample{.tip          = deci(2500),
                                    .tipMin       = deci(0),
                                    .tipMax       = deci(0),
                                    .setpoint     = deci(i < 50 ? 2000 : 3500),
                                    .pid          = {},
                                    .halfCycles   = 10,
                                    .heatedCycles = 0});
        }
        auto const  c      = Tui::temperatureChart(h, 100, 46, 12);
        bool        round  = true;
        std::size_t labels = 0;
        for(auto const& row : c.rows) {
            if(!row.axis.contains("┤")) { continue; }
            ++labels;
            auto const first = row.axis.find_first_not_of(' ');
            int        v{};
            auto const end = row.axis.data() + row.axis.size();
            auto const r   = std::from_chars(row.axis.data() + first, end, v);
            round          = round && r.ec == std::errc{} && v % 10 == 0;
        }
        Test::check(labels >= 3 && round, "at least three labels, all round");
        // the step: the set series in the middle column region touches several rows
        std::size_t setRows = 0;
        for(auto const& row : c.rows) {
            for(auto const& run : row.runs) {
                if(run.style == "set" && run.text.size() <= 6) { ++setRows; }
            }
        }
        Test::check(setRows >= 3, "the step is drawn across the rows between");
    }

    Test::testCase("power, current and duty, and the big digits");
    {
        auto const sample = [](int peakMa, int heated, int of, bool on48 = false) {
            Tui::Sample x{deci(0),
                          deci(0),
                          deci(0),
                          deci(0),
                          {},
                          static_cast<std::uint8_t>(of),
                          static_cast<std::uint8_t>(heated)};
            x.current[0] = {.peak       = mA(peakMa),
                            .halfCycles = static_cast<std::uint8_t>(heated),
                            .clipped    = false};
            x.supply48   = on48;
            return x;
        };
        std::deque<Tui::Sample> const h(20, sample(12'000, 5, 10));
        using Tui::Graph;
        Test::check(near(Tui::graphValue(h, 19, Graph::duty, 0), 50), "half duty: 50 %");
        Test::check(near(Tui::graphValue(h, 19, Graph::current, 0), 12), "the peak in A");
        Test::check(std::abs(Tui::graphValue(h, 19, Graph::power, 0) - 101.82) < 0.01,
                    "24 V x 12 A / sqrt 2 over half the time: 101.8 W");
        std::deque<Tui::Sample> const high(20, sample(12'000, 5, 10, true));
        Test::check(std::abs(Tui::graphValue(high, 19, Graph::power, 0) - 203.65) < 0.01,
                    "twice that at 48 V");
        Test::check(std::isnan(Tui::graphValue(h, 19, Graph::power, 1)), "no arm B: no value");
        std::deque<Tui::Sample> const off(20, sample(0, 0, 10));
        Test::check(std::isnan(Tui::graphValue(off, 19, Graph::current, 0))
                      && near(Tui::graphValue(off, 19, Graph::power, 0), 0),
                    "heater off: no current known, 0 W");
        // blocks of ten on, ten off: smoothed over a second
        std::deque<Tui::Sample> blocks;
        for(int i = 0; i != 40; ++i) { blocks.push_back(sample(12'000, i % 2 == 0 ? 10 : 0, 10)); }
        Test::check(near(Tui::graphValue(blocks, 39, Graph::duty, 0), 50)
                      && near(Tui::graphValue(blocks, 38, Graph::duty, 0), 50),
                    "a mean over a second");
        Test::check(Tui::graphText(h, Graph::power, 0) == "102 W"
                      && Tui::graphText(h, Graph::current, 0) == "12.0 A"
                      && Tui::graphText(h, Graph::duty, 0) == "50 %"
                      && Tui::graphText(off, Graph::current, 0) == "-"
                      && Tui::graphText({}, Graph::power, 0) == "-",
                    "as the head says it");

        auto const d = Tui::graphChart(h, 20, 16, 4, Graph::duty);
        Test::check(d.rows.size() == 4 && near(d.low, 0) && near(d.high, 100), "duty: 0..100");
        Test::check(d.rows[0].axis.contains("100") && d.rows[3].axis.contains('0'), "the axis");
        auto const half  = Tui::graphChart(std::deque<Tui::Sample>(h.begin(), h.begin() + 10),
                                           20,
                                           16,
                                           4,
                                           Graph::duty);
        bool       right = false;
        for(auto const& row : half.rows) {
            right = right
                 || (row.runs.size() == 2 && row.runs.front().style.empty()
                     && row.runs.back().style == "tip");
        }
        Test::check(right, "a short history at the right");
        auto const none = Tui::graphChart({}, 20, 16, 4, Graph::current);
        Test::check(none.rows.size() == 4 && near(none.low, 0) && none.high >= 15,
                    "empty: from 0 A");
        auto const big = Tui::bigText("1.5");
        Test::check(count(big, "\n") == 2, "three rows");
    }

    Test::testCase("two arms: apart or in one graph");
    {
        std::deque<Tui::Sample> h;
        for(int i = 0; i != 100; ++i) {
            Tui::Sample x{deci(2'000), deci(0), deci(0), deci(3'000), {}, 10, 0};
            x.tipB = deci(2'500);
            h.push_back(x);
        }
        auto const has = [](Tui::Chart const& c, std::string_view style) {
            return std::ranges::any_of(c.rows, [&](auto const& row) {
                return std::ranges::any_of(row.runs,
                                           [&](auto const& r) { return r.style == style; });
            });
        };
        auto const all = Tui::temperatureChart(h, 100, 46, 10);
        auto const a   = Tui::temperatureChart(h, 100, 46, 10, Tui::Arms::onlyA);
        auto const b   = Tui::temperatureChart(h, 100, 46, 10, Tui::Arms::onlyB);
        Test::check(has(all, "tip") && has(all, "arm-b") && has(all, "set"), "one graph: both");
        Test::check(has(a, "tip") && !has(a, "arm-b") && has(a, "set"), "arm A alone");
        Test::check(!has(b, "tip") && has(b, "arm-b") && has(b, "set"), "arm B alone");
        Test::check(b.low > 200 && near(a.low, 200), "on its own scale");
        // the same value in both: cell by cell in turns, none hidden
        for(auto& x : h) { x.tipB = x.tip; }
        auto const same = Tui::temperatureChart(h, 100, 46, 10);
        Test::check(has(same, "tip") && has(same, "arm-b"), "both visible on one line");
    }

    Test::testCase("the graphs share the rows, the last ones go when the window is low");
    {
        auto const wide = Tui::layout(40, 1, 2);
        Test::check(wide.others == 2 && wide.temperatureRows == 29, "one temperature, two more");
        auto const two = Tui::layout(40, 2, 2);
        Test::check(two.others == 2 && two.temperatureRows == 14, "two temperatures, two more");
        auto const low = Tui::layout(17, 2, 4);
        Test::check(low.others == 1 && low.temperatureRows == 5, "room for one");
        auto const none = Tui::layout(6, 1, 4);
        Test::check(none.others == 0 && none.temperatureRows == 5, "room for none");
        for(std::size_t rows = 10; rows != 80; ++rows) {
            for(std::size_t t = 1; t != 3; ++t) {
                for(std::size_t wanted = 0; wanted != 5; ++wanted) {
                    auto const l = Tui::layout(rows, t, wanted);
                    Test::check(t * (l.temperatureRows + 1) + l.others * (Tui::otherRows + 1)
                                  <= rows,
                                "never too high");
                }
            }
        }
    }

    Test::testCase("the tools: which connector, what is known");
    {
        using Protocol::Socket;
        Protocol::Tools t{};
        t.selected = 1;
        t.sockets  = {Socket::tool, Socket::empty, Socket::unknown};
        auto rows  = Tui::toolRows(t);
        Test::check(rows[0].selected && rows[0].where == "CH1 J11" && rows[0].what == "a tool"
                      && rows[0].detail.contains("first heat"),
                    "a tool, its type not known before it heated");
        Test::check(rows[1].what == "empty" && rows[2].what == "?", "the others");
        Test::check(!Tui::undecided(t), "nothing to choose");
        t.type    = Cartridge::Type::c245;
        t.namedBy = mA(12'150);
        rows      = Tui::toolRows(t);
        Test::check(rows[0].what == "C245" && rows[0].detail == "24 V, told by 12.2 A", "named");
        t.type     = Cartridge::Type::c470;
        t.supply48 = true;
        Test::check(Tui::toolRows(t)[0].detail.starts_with("48 V"), "a C470 at 48 V");

        // a second one next to it, then only that one
        t.sockets[1]  = Socket::tool;
        t.readings[1] = deci(270);
        rows          = Tui::toolRows(t);
        Test::check(rows[1].cls == "warn"
                      && rows[1].detail == "27 °C, pull it: it would be heated too",
                    "second tool");
        t.sockets[0] = Socket::empty;
        Test::check(Tui::toolRows(t)[1].detail.contains("not selected"), "says so");
        Test::check(!Tui::undecided(t), "one: the station follows it");
        t.sockets[2] = Socket::tool;
        Test::check(Tui::undecided(t), "two: a person's choice");
        Test::check(Tui::toolsLine(t)
                      == "tools selected=1 J11=empty J10=tool:27.0 J9=tool:0.0 armB=- type=C470 supply=48 named=12150",
                    "--dump's line");

        Protocol::Tools w{};
        w.selected = 4;
        w.sockets  = {Socket::empty, Socket::empty, Socket::tool};
        w.armB     = Socket::tool;
        Test::check(Tui::toolRows(w)[2].what == "checking" && Tui::toolRows(w)[2].selected,
                    "J9: not said before it is known");
        w.type = Cartridge::Type::c120;
        Test::check(Tui::toolRows(w)[2].what == "tweezers 2x C120", "tweezers in J9");
        w.type = Cartridge::Type::unknown;
        w.armB = Socket::empty;
        Test::check(Tui::toolRows(w)[2].what == "arm B open" && Tui::toolRows(w)[2].cls == "warn",
                    "one tip missing");
        w.sockets[2] = Socket::empty;
        Test::check(Tui::toolRows(w)[2].what == "empty", "nothing at all");
        w.armB = Socket::tool;
        Test::check(Tui::toolRows(w)[2].what == "arm A open", "the other");
        Test::check(Tui::selectionWarning(3).contains("CH3"), "what a click does");
    }

    Test::testCase("the front as text");
    {
        Front::Shown s{
          .text   = {'3', '2', '0'},
          .points = 2,
          .blink  = false,
          .led    = {}
        };
        Test::check(Tui::digits(s) == "32.0", "connector 2's point");
        s.points = 0;
        Test::check(Tui::digits(s) == "320", "none");
        for(std::size_t i = 0; i != Front::leds; ++i) {
            Test::check(Tui::name(static_cast<Front::Led>(i)) != "?", "every light has a name");
        }
    }

    Test::testCase("the events: tools, faults, states, heat-ups, a reset");
    {
        using Protocol::Socket;
        Tui::Model m;
        auto const newest
          = [&] { return m.events().empty() ? std::string{"-"} : m.events().front().text; };
        m.apply(Protocol::Report{status(1'000)}, at(0ms));
        Test::check(newest() == "-", "the first status is no event");
        Protocol::Tools t{};
        t.selected = 1;
        t.sockets  = {Socket::empty, Socket::empty, Socket::empty};
        m.apply(Protocol::Report{t}, at(1ms));
        Test::check(newest() == "CH1 J11 selected", "the selection first");
        auto const before = m.events().size();
        m.apply(Protocol::Report{t}, at(2ms));
        Test::check(m.events().size() == before, "the same again: nothing");
        t.sockets[1] = Socket::tool;
        m.apply(Protocol::Report{t}, at(3ms));
        Test::check(newest() == "J10: a tool", "found");
        t.sockets[1] = Socket::empty;
        m.apply(Protocol::Report{t}, at(4ms));
        Test::check(newest() == "J10: empty", "pulled");
        t.type    = Cartridge::Type::c245;
        t.namedBy = mA(12'100);
        m.apply(Protocol::Report{t}, at(5ms));
        Test::check(newest() == "J11: a C245 (drew 12.1 A)", "named");
        t.selected = 4;
        t.armB     = Socket::tool;
        m.apply(Protocol::Report{t}, at(6ms));
        Test::check(newest() == "CH4 J9 selected", "another selection");

        auto s     = status(2'000);
        s.tipFault = 11;
        m.apply(Protocol::Report{s}, at(7ms));
        Test::check(newest().starts_with("Er11 a tool in another connector")
                      && m.events().front().cls == "warn",
                    "a held fault");
        m.apply(Protocol::Report{status(3'000)}, at(8ms));
        Test::check(newest() == "Er11 is gone", "and its end");
        s          = status(4'000, Protocol::Flag::tipNotHeating);
        s.tipFault = 9;
        m.apply(Protocol::Report{s}, at(9ms));
        Test::check(m.events().front().cls == "bad", "a latched one");
        m.apply(Protocol::Report{status(100)}, at(10ms));
        Test::check(newest() == "the station started again" && !m.tools(),
                    "a reset forgets the tools");

        m.apply(Protocol::Report{telemetry(250, 3'000, 10)}, at(1'000ms));
        m.apply(Protocol::Report{telemetry(2'900, 3'000, 10)}, at(3'000ms));
        Test::check(newest() == "the station started again", "not there yet");
        m.apply(Protocol::Report{telemetry(2'960, 3'000, 10)}, at(4'200ms));
        Test::check(newest() == "25 to 300 °C in 3.2 s", "the heat-up's time");
        auto const n = m.events().size();
        m.apply(Protocol::Report{telemetry(2'500, 3'000, 10)}, at(5'000ms));
        m.apply(Protocol::Report{telemetry(3'000, 3'000, 10)}, at(6'000ms));
        Test::check(m.events().size() == n, "a dip at a joint is no heat-up");
        // plugged in with the setpoint unchanged: timed from the end of Er10
        s          = status(200'000);
        s.tipFault = 10;
        m.apply(Protocol::Report{s}, at(6'100ms));
        m.apply(Protocol::Report{telemetry(3'600, 3'000, 0)}, at(6'200ms));
        m.apply(Protocol::Report{status(201'000)}, at(6'300ms));
        m.apply(Protocol::Report{telemetry(300, 3'000, 10)}, at(6'400ms));
        m.apply(Protocol::Report{telemetry(2'980, 3'000, 10)}, at(8'900ms));
        Test::check(newest() == "30 to 300 °C in 2.5 s", newest().c_str());
        for(int i = 0; i != 300; ++i) {
            t.sockets[1] = i % 2 == 0 ? Socket::tool : Socket::empty;
            m.apply(Protocol::Report{t}, at(9'000ms));
        }
        Test::check(m.events().size() == Tui::eventsKept, "a bounded list");
    }

    Test::testCase("heater off by its gains, the connector's tunable");
    {
        Tui::Model m;
        Test::check(!m.gainsAreZero(), "nothing known yet");
        Protocol::Tunables t{};
        t.values = Remote::defaults();
        m.apply(Protocol::Report{t}, at(0ms));
        Test::check(!m.gainsAreZero(), "the defaults heat");
        t.values.kp = {};
        t.values.ki = {};
        m.apply(Protocol::Report{t}, at(1ms));
        Test::check(m.gainsAreZero(), "both 0");
        Test::check(m.selectChannel(4) && !m.selectChannel(0) && !m.selectChannel(5), "1..4 only");
    }

    Test::testCase("frames from the host's reader");
    {
        Host::FrameReader<Protocol::Report> reader;
        auto const                          a = Host::frame(Protocol::Report{status(1)});
        auto const                          b = Host::frame(Protocol::Report{telemetry(1, 2, 3)});
        std::vector<std::byte>              stream{std::byte{0x42}};
        stream.insert(stream.end(), a.begin(), a.end());
        stream.insert(stream.end(), b.begin(), b.end());
        reader.append(std::span<std::byte const>{stream}.first(stream.size() - 3));
        auto const first = reader.next();
        Test::check(first && std::holds_alternative<Protocol::Status>(*first),
                    "first after garbage");
        Test::check(!reader.next(), "second not whole yet");
        reader.append(std::span<std::byte const>{stream}.last(3));
        auto const second = reader.next();
        Test::check(second && std::holds_alternative<Protocol::Telemetry>(*second),
                    "second once whole");
    }
    return Test::finish();
}
