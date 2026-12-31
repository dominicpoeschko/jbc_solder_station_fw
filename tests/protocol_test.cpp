// remote/Protocol.hpp: every command and report fits a frame and comes back through aglio's
// Packager; a corrupted, a split and a garbage-led frame.
#include "remote/Protocol.hpp"

#include "Check.hpp"

#include <vector>

namespace {
static_assert(Protocol::Packager::requireAlwaysFits<Protocol::Command>());
static_assert(Protocol::Packager::requireAlwaysFits<Protocol::Report>());

template<typename Variant>
bool roundTrip(Variant const& in) {
    std::vector<std::byte> buffer;
    if(!Protocol::Packager::pack(buffer, in)) { return false; }
    Variant    out{};
    auto const r = Protocol::Packager::unpack(buffer, out);
    return r && r->consumed == buffer.size() && out.index() == in.index();
}

/// `in` packed, unpacked as an `Out` (the same type unless named); a default `Out` when it does not unpack.
template<typename Out = void,
         typename In>
auto through(In const& in) {
    using O = std::conditional_t<std::is_void_v<Out>, In, Out>;
    std::vector<std::byte> buffer;
    static_cast<void>(Protocol::Packager::pack(buffer, in));
    O out{};
    static_cast<void>(Protocol::Packager::unpack(buffer, out));
    return out;
}

template<typename Out,
         typename In>
bool unpacks(In const& in) {
    std::vector<std::byte> buffer;
    static_cast<void>(Protocol::Packager::pack(buffer, in));
    Out out{};
    return Protocol::Packager::unpack(buffer, out).has_value();
}

}   // namespace

// glaze reflects it: a type with linkage, so not in the anonymous namespace
namespace ProtocolTest {
/// A host that knows one tunable more than this station: Command's first two alternatives, the tunables plus one.
struct WideSet {
    std::uint16_t seq;
    std::variant<Protocol::DegC,
                 Protocol::DegC,
                 Protocol::Kp,
                 Protocol::Ki,
                 Protocol::Kd,
                 Protocol::Millis16,
                 Protocol::Seconds16,
                 Protocol::Seconds16,
                 Protocol::Channel,
                 Protocol::Loudness,
                 Protocol::Seconds16>
      value;
};

using WideCommand = std::variant<Protocol::Get, WideSet>;
static_assert(std::variant_size_v<decltype(WideSet{}.value)> == Remote::count + 1);
}   // namespace ProtocolTest

namespace {
using ProtocolTest::WideCommand;
using ProtocolTest::WideSet;
}   // namespace

int main() {
    using namespace Protocol;

    Test::testCase("the CRC: CRC-16/CCITT-FALSE, the table as the bit-by-bit definition");
    {
        constexpr std::array check{std::byte{'1'},
                                   std::byte{'2'},
                                   std::byte{'3'},
                                   std::byte{'4'},
                                   std::byte{'5'},
                                   std::byte{'6'},
                                   std::byte{'7'},
                                   std::byte{'8'},
                                   std::byte{'9'}};
        static_assert(Crc::calc(check) == 0x29B1, "the catalogue's check value of \"123456789\"");
        Test::check(Crc::calc(check) == 0x29B1, "check value 0x29B1");
        std::array<std::byte, 300> data{};
        std::uint32_t              x = 1;
        for(auto& b : data) {
            x = x * 1'103'515'245U + 12'345U;
            b = static_cast<std::byte>(x >> 16U);
        }
        bool same = true;
        for(std::size_t n = 0; n <= data.size(); ++n) {
            auto const part = std::span<std::byte const>{data}.first(n);
            same            = same && Crc::calc(part) == Crc::calcBitwise(part);
        }
        Test::check(same, "every length 0..300 of pseudo-random bytes alike");
    }

    Test::testCase("every command");
    Test::check(roundTrip(Command{Get{1}}), "Get");
    Test::check(roundTrip(Command{
                  SetTunable{2, Remote::tunable<Remote::kd>(Remote::info<Remote::kd>().max)}
    }),
                "SetTunable");
    Test::check(roundTrip(Command{ResetTunables{3}}), "ResetTunables");
    Test::check(roundTrip(Command{ClearCounters{4}}), "ClearCounters");
    Test::check(roundTrip(Command{StoreTunables{5}}), "StoreTunables");
    Test::check(roundTrip(Command{
                  ForceOutputs{6, tip1Sw | tipComSw, tipComSw, Millis16{2000}}
    }),
                "ForceOutputs");
    Test::check(roundTrip(Command{
                  SetCalibration{7, TipReading::defaultCalibration}
    }),
                "SetCalibration");

    Test::testCase("every report");
    Test::check(roundTrip(Report{Telemetry{}}), "Telemetry");
    Test::check(roundTrip(Report{Status{}}), "Status");
    Test::check(roundTrip(Report{Tools{}}), "Tools");
    Test::check(roundTrip(Report{Diagnostics{}}), "Diagnostics");
    {
        Diagnostics largest{};
        largest.transformer = DeciDegC{-400, deciDegC};
        largest.stuck       = StuckSwitch{};
        Test::check(roundTrip(Report{largest}), "Diagnostics with every optional set fits a frame");
    }
    Test::check(roundTrip(Report{
                  Tunables{Remote::defaults(), Remote::defaults()}
    }),
                "Tunables");
    {
        auto stored     = Remote::defaults();
        stored.kd       = Kd{std::uint16_t{1'234}, milliOf<secondPerDegC>};
        stored.standby  = Seconds16{1'800};
        auto const  out = through(Report{
          Tunables{Remote::defaults(), stored}
        });
        auto const* t   = std::get_if<Tunables>(&out);
        Test::check(t != nullptr && t->stored == stored && t->values == Remote::defaults(),
                    "Tunables keeps both sets");
    }
    Test::check(roundTrip(Report{
                  Ack{9, Ack::Code::clamped}
    }),
                "Ack");
    Test::check(roundTrip(Report{
                  TipCalibration{TipReading::defaultCalibration, false, false}
    }),
                "TipCalibration");

    Test::testCase("values survive");
    {
        auto const  out = through(Command{
          SetTunable{0xBEEF, Remote::tunable<Remote::standby>(Seconds16{65'535})}
        });
        auto const* s   = std::get_if<SetTunable>(&out);
        Test::check(s != nullptr && s->seq == 0xBEEF && s->value.index() == Remote::standby
                      && *std::get_if<Remote::standby>(&s->value) == Seconds16{65'535},
                    "SetTunable fields");
    }
    {
        // the tunable's index is the variant's: one past them does not decode (no Ack, a malformed frame)
        WideSet last{.seq = 1, .value = {}};
        last.value.emplace<Remote::sound>(Protocol::silent);
        WideSet past{.seq = 2, .value = {}};
        past.value.emplace<Remote::count>(Seconds16{42});
        auto const  out = through<Command>(WideCommand{last});
        auto const* s   = std::get_if<SetTunable>(&out);
        Test::check(s != nullptr && s->value.index() == Remote::sound
                      && *std::get_if<Remote::sound>(&s->value) == Protocol::silent,
                    "the last tunable, from a wider host");
        Test::check(!unpacks<Command>(WideCommand{past}), "a tunable past the station's: refused");
    }
    {
        Status in{};
        in.state = State::shutdown;
        in.adc   = AdcState::waitHeaterTurnOff;
        in.flags = Flag::latched | Flag::tipRemoved;
        in.front = {
          .text   = {'S', 'L', 'P'},
          .points = 4,
          .blink  = true,
          .led    = Front::Led::sleep
        };
        in.sound        = Front::Sound::endSoon;
        in.preset       = DegC{std::uint16_t{512}, si::degree_Celsius};
        in.uptime       = Uptime{4'294'967'296ULL + 3'600'123ULL};   // past 2^32 ms: 49.7 days
        in.latchIn      = Seconds32{};
        auto const  out = through(Report{in});
        auto const* s   = std::get_if<Status>(&out);
        Test::check(s != nullptr && s->state == State::shutdown
                      && s->adc == AdcState::waitHeaterTurnOff
                      && s->flags == (Flag::latched | Flag::tipRemoved) && s->front == in.front
                      && s->sound == Front::Sound::endSoon
                      && s->preset == DegC{std::uint16_t{512}, si::degree_Celsius}
                      && s->uptime == Uptime{4'294'967'296ULL + 3'600'123ULL},
                    "Status fields");
    }
    {
        Diagnostics in{};
        in.mainsHalfPeriod = {Micros16{10'000}, Micros16{9'990}};
        in.transformer     = std::nullopt;
        in.resetCause      = ResetCause::wdt;
        in.uart.badBytes   = 77;
        in.probe.framesIn  = 123'456;
        constexpr auto mA  = mp_units::si::milli<mp_units::si::ampere>;
        in.offCurrent[0]   = OffCurrent{
          .mean       = MilliAmps16{-12'222, mA},
          .extreme    = MilliAmps16{-12'225, mA},
          .halfCycles = 50
        };
        in.stuck = StuckSwitch{
          .current     = MilliAmps16{-12'222, mA},
          .positive    = true,
          .runPositive = 3,
          .runNegative = 0,
          .outputs     = tip1Sw | tip1TcSw,
          .forced      = 0
        };
        auto const  out = through(Report{in});
        auto const* d   = std::get_if<Diagnostics>(&out);
        Test::check(d != nullptr && d->mainsHalfPeriod[1] == Micros16{9'990} && !d->transformer
                      && d->resetCause == ResetCause::wdt && d->uart.badBytes == 77
                      && d->probe.framesIn == 123'456,
                    "Diagnostics fields");
        Test::check(d != nullptr && d->offCurrent[0].mean == MilliAmps16{-12'222, mA}
                      && d->offCurrent[0].halfCycles == 50 && d->offCurrent[1].halfCycles == 0
                      && d->stuck && d->stuck->current == MilliAmps16{-12'222, mA}
                      && d->stuck->positive && d->stuck->runPositive == 3
                      && d->stuck->outputs == (tip1Sw | tip1TcSw),
                    "Diagnostics: the off current and what Er9 tripped on");
    }
    {
        Telemetry in{};
        in.tip          = DeciDegC{std::int16_t{-12}, deciDegC};
        in.tipMax       = DeciDegC{std::int16_t{4'500}, deciDegC};
        in.pid          = HalfCycles100{std::uint16_t{1'000}, hundredths};
        in.heatedCycles = 7;
        auto const  out = through(Report{in});
        auto const* t   = std::get_if<Telemetry>(&out);
        Test::check(t != nullptr && t->tip == DeciDegC{std::int16_t{-12}, deciDegC}
                      && t->tipMax == DeciDegC{std::int16_t{4'500}, deciDegC}
                      && t->pid == HalfCycles100{std::uint16_t{1'000}, hundredths}
                      && t->heatedCycles == 7 && !t->armB,
                    "Telemetry fields");
        constexpr auto mA = mp_units::si::milli<mp_units::si::ampere>;
        in.armB           = ArmB{
          .tip = DeciDegC{std::int16_t{3'201}, deciDegC},
          .pid = HalfCycles100{std::uint16_t{420}, hundredths},
          .current
          = {.peak = MilliAmps16{std::int16_t{13'600}, mA}, .halfCycles = 3, .clipped = true}
        };
        auto const  both = through(Report{in});
        auto const* u    = std::get_if<Telemetry>(&both);
        Test::check(u != nullptr && u->armB
                      && u->armB->tip == DeciDegC{std::int16_t{3'201}, deciDegC}
                      && u->armB->pid == HalfCycles100{std::uint16_t{420}, hundredths}
                      && u->armB->current.peak == MilliAmps16{std::int16_t{13'600}, mA}
                      && u->armB->current.halfCycles == 3 && u->armB->current.clipped
                      && u->current.halfCycles == 0,
                    "Telemetry: tweezers' arm B");
    }

    {
        TipReading::Calibration const cal{
          .perCount = TipReading::PerCount{std::uint16_t{0xFFFF}, TipReading::centiDegCQ15},
          .offset   = TipReading::Offset{std::int16_t{-15'000},    TipReading::centiDegC}
        };
        auto const  cmd = through(Command{
          SetCalibration{0xCAFE, cal}
        });
        auto const* c   = std::get_if<SetCalibration>(&cmd);
        Test::check(c != nullptr && c->seq == 0xCAFE && c->calibration == cal,
                    "SetCalibration fields: the largest gain, a negative offset");
        auto const  rep = through(Report{
          TipCalibration{cal, true, true}
        });
        auto const* t   = std::get_if<TipCalibration>(&rep);
        Test::check(t != nullptr && t->value == cal && t->calibrated && t->pending,
                    "TipCalibration fields");
        auto const  ack = through(Report{
          Ack{3, Ack::Code::outOfRange}
        });
        auto const* a   = std::get_if<Ack>(&ack);
        Test::check(a != nullptr && a->code == Ack::Code::outOfRange, "Ack outOfRange");
    }

    Test::testCase("a flipped byte is refused, a split frame waits, garbage is skipped");
    {
        std::vector<std::byte> buffer;
        static_cast<void>(Packager::pack(buffer, Command{Get{5}}));
        auto broken = buffer;
        broken.back() ^= std::byte{0x01};
        Command out{};
        Test::check(!Packager::unpack(broken, out), "corrupt refused");
        auto const half = std::span<std::byte const>{buffer}.first(buffer.size() / 2);
        auto const r    = Packager::unpack(half, out);
        Test::check(!r && r.error().consumed == 0, "partial frame consumes nothing");

        // garbage in front of a frame is skipped as part of the frame's unpack (consumed covers both)
        std::vector<std::byte> noisy{std::byte{0x00}, std::byte{0xC0}, std::byte{0x55}};
        noisy.insert(noisy.end(), buffer.begin(), buffer.end());
        auto const res = Packager::unpack(noisy, out);
        Test::check(res && res->consumed == noisy.size() && std::get<Get>(out).seq == 5,
                    "frame found behind 3 bytes of garbage");
    }
    return Test::finish();
}
