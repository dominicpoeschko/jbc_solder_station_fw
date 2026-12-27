// remote/Handler.hpp and remote/Tunables.hpp: clamping, the latch refusing, what each command asks
// the firmware to do.
#include "remote/Handler.hpp"

#include "Check.hpp"

namespace {
using Code = Protocol::Ack::Code;

constexpr Protocol::Kp kpOf(std::uint16_t milli) {
    return Protocol::Kp{milli, Protocol::milliOf<Protocol::perDegC>};
}

constexpr Protocol::Kd kdOf(std::uint16_t milli) {
    return Protocol::Kd{milli, Protocol::milliOf<Protocol::secondPerDegC>};
}
}   // namespace

int main() {
    using namespace Protocol;

    Test::testCase("defaults are inside their ranges");
    {
        auto const d  = Remote::defaults();
        bool       ok = true;
        Remote::forEach([&](auto idx) {
            auto const& info = Remote::info<idx>();
            ok = ok && info.min <= Remote::at<idx>(d) && Remote::at<idx>(d) <= info.max;
        });
        Test::check(ok, "every default in range");
        Test::check(Remote::info<Remote::solder>().max <= degC(512),
                    "remote solder max within the knob's range");
    }

    Test::testCase("set, in range");
    {
        auto       v = Remote::defaults();
        auto const out
          = Remote::handle(SetTunable{1, Remote::tunable<Remote::kp>(kpOf(450))}, v, false);
        Test::check(out.ack.seq == 1 && out.ack.code == Code::ok, "ok");
        Test::check(out.changed && !out.solderChanged && v.kp == kpOf(450), "kp taken");
    }

    Test::testCase("set, clamped both ways");
    {
        auto v = Remote::defaults();
        auto out
          = Remote::handle(SetTunable{2, Remote::tunable<Remote::solder>(degC(9'999))}, v, false);
        Test::check(out.ack.code == Code::clamped && v.solder == Remote::maxRemote,
                    "solder capped at maxRemote");
        Test::check(out.changed && out.solderChanged, "solder change reported");
        out = Remote::handle(SetTunable{3, Remote::tunable<Remote::tau>(Millis16{4})}, v, false);
        Test::check(out.ack.code == Code::clamped && v.tau == Remote::info<Remote::tau>().min,
                    "tau raised to its min");
    }

    Test::testCase("set to the value it has: ok, nothing changed");
    {
        auto       v = Remote::defaults();
        auto const out
          = Remote::handle(SetTunable{4, Remote::tunable<Remote::sleep>(v.sleep)}, v, false);
        Test::check(out.ack.code == Code::ok && !out.changed, "no change");
    }

    Test::testCase("the raw counts a host's editor uses");
    {
        auto const v = Remote::defaults();
        Test::check(Remote::rawAt(v, Remote::kp) == 800 && Remote::view(Remote::kp).decimals == 3
                      && Remote::view(Remote::tau).fallback == 100
                      && Remote::view(Remote::standby).unit == "s",
                    "counts and decimals");
        auto const big = Remote::tunableAt(Remote::sleep, -5);
        Test::check(big.index() == Remote::sleep && *std::get_if<Remote::sleep>(&big) == degC(0),
                    "a count past its type: clamped into the type, not the range");
        auto const far = Remote::tunableAt(Remote::kd, 9'000);
        auto       w   = v;
        auto const out = Remote::handle(SetTunable{5, far}, w, false);
        Test::check(*std::get_if<Remote::kd>(&far) == kdOf(9'000) && out.ack.code == Code::clamped
                      && w.kd == Remote::info<Remote::kd>().max,
                    "past the range: the station clamps and says so");
    }

    Test::testCase("latched: every change refused, Get still answered");
    {
        auto v = Remote::defaults();
        auto out
          = Remote::handle(SetTunable{6, Remote::tunable<Remote::solder>(degC(200))}, v, true);
        Test::check(out.ack.code == Code::refused && !out.changed && v == Remote::defaults(),
                    "set refused");
        out = Remote::handle(ResetTunables{7}, v, true);
        Test::check(out.ack.code == Code::refused, "reset refused");
        out = Remote::handle(Get{8}, v, true);
        Test::check(out.ack.code == Code::ok && out.sendAll, "get answered");
    }

    Test::testCase("reset: RAM tunables back, solder temperature kept");
    {
        auto v         = Remote::defaults();
        v.solder       = degC(350);
        v.kd           = kdOf(1);
        v.standby      = Seconds16{60};
        auto const out = Remote::handle(ResetTunables{9}, v, false);
        auto const d   = Remote::defaults();
        Test::check(out.changed && !out.solderChanged, "changed, solder untouched");
        Test::check(v.solder == degC(350) && v.kd == d.kd && v.standby == d.standby, "values");
        Test::check(!Remote::handle(ResetTunables{10}, v, false).changed,
                    "second reset changes nothing");
    }

    Test::testCase("store: asked for, refused while latched");
    {
        auto       v   = Remote::defaults();
        auto const out = Remote::handle(StoreTunables{12}, v, false);
        Test::check(out.store && out.ack.code == Code::ok && !out.changed, "store asked");
        auto const latched = Remote::handle(StoreTunables{13}, v, true);
        Test::check(!latched.store && latched.ack.code == Code::refused, "refused while latched");
    }

    Test::testCase("a stored set is clamped on load");
    {
        Remote::Values v{};
        v.solder     = degC(9'999);
        v.tau        = Millis16{1};
        auto const s = Remote::sanitized(v);
        Test::check(s.solder == Remote::maxRemote && s.tau == Remote::info<Remote::tau>().min
                      && s.standby == Remote::info<Remote::standby>().min,
                    "clamped");
        Test::check(Remote::sanitized(Remote::defaults()) == Remote::defaults(),
                    "defaults untouched");
    }

    Test::testCase(
      "force outputs: taken, values masked, hold clamped, unknown bits and the latch refused");
    {
        auto       v = Remote::defaults();
        auto const ok
          = Remote::handle(ForceOutputs{20, tip1Sw | tipComSw, 0xFFFF, Millis16{3000}}, v, false);
        Test::check(ok.force && ok.ack.code == Code::ok, "taken");
        Test::check(ok.forceMask == (tip1Sw | tipComSw) && ok.forceValues == (tip1Sw | tipComSw),
                    "values cut to the mask");
        Test::check(ok.forceHold == Millis16{3000} && !ok.changed,
                    "hold as asked, no tunable touched");
        auto const longer
          = Remote::handle(ForceOutputs{21, sleepSw, 0, Millis16{60'000}}, v, false);
        Test::check(longer.force && longer.forceHold == maxForce
                      && longer.ack.code == Code::clamped,
                    "a long hold clamped to maxForce");
        auto const release = Remote::handle(ForceOutputs{22, 0, 0, Millis16{0}}, v, false);
        Test::check(release.force && release.forceMask == 0, "mask 0: a release");
        auto const unknown
          = Remote::handle(ForceOutputs{23, 1U << 11U, 0, Millis16{100}}, v, false);
        Test::check(!unknown.force && unknown.ack.code == Code::badIndex,
                    "an output the board has not");
        auto const latched
          = Remote::handle(ForceOutputs{24, tipComSw, tipComSw, Millis16{100}}, v, true);
        Test::check(!latched.force && latched.ack.code == Code::refused, "refused while latched");
    }

    Test::testCase(
      "calibration: taken in range, outOfRange outside and nothing else, refused while latched");
    {
        auto const cal = [](std::uint16_t q15, std::int16_t offset) {
            return TipReading::Calibration{
              .perCount = TipReading::PerCount{   q15, TipReading::centiDegCQ15},
              .offset   = TipReading::Offset{offset,    TipReading::centiDegC}
            };
        };
        auto       v  = Remote::defaults();
        auto const ok = Remote::handle(SetCalibration{30, cal(27'650, -2'500)}, v, false);
        Test::check(ok.calibrate && ok.calibration == cal(27'650, -2'500)
                      && ok.ack.code == Code::ok,
                    "taken as sent");
        Test::check(!ok.changed && !ok.store && v == Remote::defaults(),
                    "no tunable touched, no tunable store");
        auto const back
          = Remote::handle(SetCalibration{31, TipReading::defaultCalibration}, v, false);
        Test::check(back.calibrate && back.calibration == TipReading::defaultCalibration,
                    "the defaults are a calibration too");
        for(auto const bad : {cal(18'267, 0), cal(36'536, 15'001), cal(36'536, -15'001)}) {
            auto const out = Remote::handle(SetCalibration{32, bad}, v, false);
            Test::check(!out.calibrate && out.ack.code == Code::outOfRange,
                        "one past a limit: outOfRange, not clamped");
        }
        auto const latched = Remote::handle(SetCalibration{33, cal(27'650, 0)}, v, true);
        Test::check(!latched.calibrate && latched.ack.code == Code::refused,
                    "refused while latched");
        auto const reset = Remote::handle(ResetTunables{34}, v, false);
        Test::check(!reset.calibrate, "ResetTunables does not touch it");
    }

    Test::testCase("clear counters");
    {
        auto v = Remote::defaults();
        Test::check(Remote::handle(ClearCounters{11}, v, false).clearCounters, "asked");
    }
    return Test::finish();
}
