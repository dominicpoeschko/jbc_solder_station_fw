#pragma once
// A tool in one of the other connectors: J9..J11 share shell and COM, so a second cartridge is heated through them with its
// own switch open (measured 2026-12-29: two C245, 0.5 .. 0.9 of the heated one's rise, 18 A). Its current does not give it
// away in every mix (a C470 with a C245 beside it draws about what one C245 does), its thermocouple does: with only the heated
// connector's switch closed, a cartridge in another one reads its temperature, and an empty input is at the upper rail in
// at least one mains polarity (raw 65520, the other anything; measured the same day).
//
// So now and then one frame of HeatFrame.hpp is a look: no heat, no holder pulse, and between the PID's readings the
// amplifier goes over the other connectors, two crossings (both polarities) each:
//
//   crossing into slot 0   the PID's reading as always; at its peak: the first other connector on the amplifier
//   crossings 1, 2         that one;  at slot 2's peak: the second
//   crossings 3, 4         that one;  at slot 4's peak: back to the heated connector, 2.5 half-cycles before its reading
//
// With nothing in the heated connector the others read open whatever is in them: the shell and COM wires hang on nothing.
// Nothing can heat then either, and a cartridge that goes in is looked at before its first heat. To tell the user where a tool
// is (sockets()), there is a scan instead, over several frames without heat: both other connectors in turn, with the amplifier
// its own tip switch closes too, in place of the heated connector's - the common switch stays open. The wires then need up to
// 0.1 s until the input says what is there (measured 2026-12-29: 33 C with a tool, open without one, in 12 of 12 changeovers
// from the next 100 ms window on), the heated connector's as well when its switch is closed again: none of its readings count
// before that. A scan holds nothing and clears nothing.
#include "HeatFrame.hpp"
#include "TimingConfig.hpp"
#include "TipGuard.hpp"
#include "TipReading.hpp"
#include "remote/Outputs.hpp"

#include <array>
#include <cstdint>
#include <optional>

struct SecondTool {
    using Centi = TipReading::Centi;
    static_assert(Protocol::channels == 3 && HeatFrame::length >= 7);

    /// One other connector's two conversions of the last look (raw, for the log).
    struct Pair {
        std::uint8_t  channel{};
        std::uint16_t first{};
        std::uint16_t second{};
    };

    using Socket = Protocol::Socket;

    /// The heated connector's own input: fine; open (Er10 and its reading jumps); steady again, Er10 still held.
    enum class Heated : std::uint8_t { ready, open, back };

    template<typename Guard>
    static constexpr Heated heatedOf(Guard const& g) {
        if(g.fault() != TipFault::jumping) { return Heated::ready; }
        return g.steadyAgain() ? Heated::back : Heated::open;
    }

    /// Frames between two scans: the heated connector's own readings, the holder's pulse.
    static constexpr std::uint32_t scanFrames = 4;
    /// Half-cycles from closing another connector's switch to the second of its two readings, and from closing the heated
    /// one's again until its readings count.
    static constexpr std::uint32_t scanSettle = 20;
    static constexpr std::uint32_t ownSettle  = 15;
    static_assert(ownSettle <= scanSettle);

    /// The other connectors, in the order they are looked at.
    static constexpr std::uint8_t other(std::uint8_t own,
                                        std::size_t  i) {
        auto const first = static_cast<std::uint8_t>(own == 1 ? 2 : 1);
        return i == 0 ? first : static_cast<std::uint8_t>(own == 3 ? 2 : 3);
    }

    /// A cartridge on the input: two conversions of opposite polarity that agree and are a temperature.
    static constexpr bool occupied(Centi a,
                                   Centi b) {
        constexpr Centi jumpMax{safetyConfig::jumpMax};
        constexpr Centi overRange{safetyConfig::overRange};
        return TipReading::distance(a, b) <= jumpMax && a <= overRange && b <= overRange;
    }

    /// At the PID's reading: is the frame that begins a look? `wantsHeat`: the PID asks for heat - none before a clean look
    /// since the last doubt(). `held`: the guard holds for a second tool and waits for it to go. `heated`: an open one is
    /// scanned past; one that is back is left alone, so that its hold ends in time.
    constexpr bool begin(std::uint8_t own,
                         bool         wantsHeat,
                         bool         held,
                         Heated       heated) {
        if(scanning_) {
            if(step_ < 2 || amplifier_ != own || since_ < ownSettle) { return true; }
            scanning_ = false;
            frames_   = 0;
        }
        ++frames_;
        if(heated != Heated::ready && !held) {
            clean_ = false;
            if(heated == Heated::back || frames_ < scanFrames) { return false; }
            amplifier_ = own;
            scanning_  = true;
            step_      = 0;
            seen_      = false;
            return true;
        }
        if(!held && !seen_ && !(wantsHeat && !clean_)
           && frames_ < safetyConfig::secondToolLookFrames)
        {
            return false;
        }
        frames_    = 0;
        complete_  = 0;
        amplifier_ = own;
        return true;
    }

    /// At slot `slot`'s peak in a look: the connector the amplifier goes to now; nullopt: it stays.
    constexpr std::optional<std::uint8_t> next(std::uint8_t  own,
                                               std::uint32_t slot) {
        if(scanning_) {
            auto const at = step_ < 2 ? other(own, step_) : own;
            if(at == amplifier_) { return std::nullopt; }
            amplifier_ = at;
            since_     = 0;
            return at;
        }
        auto const to = slot == 0 ? other(own, 0) : slot == 2 ? other(own, 1) : own;
        if(slot % 2 != 0 || slot > 4 || to == amplifier_) { return std::nullopt; }
        amplifier_ = to;
        return to;
    }

    /// At a crossing in a look: slot 4's peak never came and the amplifier is still on another connector - back now.
    constexpr bool overdue(std::uint8_t  own,
                           std::uint32_t slot) {
        if(scanning_ || slot <= 4 || amplifier_ == own) { return false; }
        amplifier_ = own;
        return true;
    }

    /// A crossing's conversion in a look. True once, when both others were read: seen() is this look's.
    constexpr bool take(std::uint8_t  own,
                        std::uint32_t slot,
                        std::uint16_t raw,
                        Centi         sample) {
        if(scanning_) {
            scan(own, sample);
            return false;
        }
        if(slot == 0 || slot > 4) { return false; }
        std::size_t const i = (slot - 1) / 2;
        // a peak that never came left the amplifier where it was: this look says nothing
        if(amplifier_ != other(own, i)) { return false; }
        if(slot % 2 != 0) {
            sample_   = sample;
            pairs_[i] = Pair{.channel = amplifier_, .first = raw, .second = 0};
            return false;
        }
        pairs_[i].second = raw;
        if(i == 0) {
            seenNow_ = occupied(sample_, sample);
            noteLook(seenNow_, sample);
            complete_ = 1;
            if(seenNow_) { at_ = Found{.channel = amplifier_, .reading = sample}; }
            return false;
        }
        if(complete_ != 1) { return false; }
        noteLook(occupied(sample_, sample), sample);
        if(!seenNow_ && occupied(sample_, sample)) {
            seenNow_ = true;
            at_      = Found{.channel = amplifier_, .reading = sample};
        }
        seen_  = seenNow_;
        clean_ = !seenNow_;
        return true;
    }

    /// Another cartridge, another connector, forced outputs: nothing heats before the next clean look.
    constexpr void doubt() { clean_ = false; }

    /// The last whole look saw a cartridge in another connector.
    [[nodiscard]] constexpr bool seen() const { return seen_; }

    /// A scan runs: the amplifier's connector has its tip switch closed, not the heated one, and no reading is the heated one's.
    [[nodiscard]] constexpr bool scanning() const { return scanning_; }

    /// Connector `channel` as last looked at (never the heated one's), and what it read then.
    [[nodiscard]] constexpr Socket socket(std::uint8_t channel) const {
        return sockets_[channel - 1U];
    }

    [[nodiscard]] constexpr Centi reading(std::uint8_t channel) const {
        return readings_[channel - 1U];
    }

    /// The tip switches closed while nothing heats: every switch-off (one before each crossing) writes them, in a scan too.
    [[nodiscard]] constexpr std::uint16_t atRest(std::uint8_t own) const {
        return Protocol::tipSwitch(scanning_ ? amplifier_ : own);
    }

    /// The switches are somebody else's now (Temp::endLook): no scan goes on.
    constexpr void breakOff() { scanning_ = false; }

    /// Another connector is heated from now on: nothing known.
    constexpr void forget() {
        breakOff();
        sockets_ = {};
        once_    = {};
        doubt();
    }

    /// Which connector's thermocouple is on the amplifier during a look.
    [[nodiscard]] constexpr std::uint8_t amplifier() const { return amplifier_; }

    /// Where a look last saw one, and what it read.
    struct Found {
        std::uint8_t channel{};
        Centi        reading{};
    };

    [[nodiscard]] constexpr Found found() const { return at_; }

    [[nodiscard]] constexpr std::array<Pair,
                                       2>
    pairs() const {
        return pairs_;
    }

private:
    /// A crossing's conversion in a scan. A changeover whose peak never came is only later: next() asks again at the next one.
    constexpr void scan(std::uint8_t own,
                        Centi        sample) {
        if(since_ < scanSettle) { ++since_; }
        if(step_ == 2 || amplifier_ != other(own, step_)) { return; }
        if(since_ == scanSettle) {
            note(occupied(sample_, sample), sample);
            ++step_;
        }
        sample_ = sample;
    }

    /// The amplifier's connector was read.
    constexpr void note(bool  tool,
                        Centi reading) {
        sockets_[amplifier_ - 1U]  = tool ? Socket::tool : Socket::empty;
        readings_[amplifier_ - 1U] = reading;
    }

    /// ... in a look: a tool only when two in a row saw it there, as the guard holds only then. Right after full heat an empty input
    /// now and then reads its floor in both polarities, for one look (measured 2026-12-29, 3 times in 25 s); after one that saw
    /// something the next frame looks again anyway.
    constexpr void noteLook(bool  tool,
                            Centi reading) {
        auto&      once  = once_[amplifier_ - 1U];
        bool const known = !tool || once || sockets_[amplifier_ - 1U] == Socket::tool;
        once             = tool;
        if(known) { note(tool, reading); }
    }

    std::uint32_t       frames_{};
    std::uint32_t       complete_{};   // connectors read in this look
    std::uint8_t        amplifier_{1};
    bool                clean_{false};
    bool                seen_{false};
    bool                seenNow_{false};
    Centi               sample_{};
    Found               at_{};
    std::array<Pair, 2> pairs_{};
    bool                scanning_{false};
    std::uint8_t
      step_{};   // of a scan: the first other connector, the second, the heated one again
    std::uint32_t since_{};   // half-cycles since the scan's last changeover, up to scanSettle
    std::array<Socket, Protocol::channels> sockets_{};
    std::array<bool, Protocol::channels>   once_{};   // the last look saw a tool there
    std::array<Centi, Protocol::channels>  readings_{};
};
