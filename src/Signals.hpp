#pragma once
// What the front shows (remote/Front.hpp), out of the station's state: a pure function with a memory, no hardware - it only reads, and
// nothing here reaches the heater. The firmware asks it every Signals::period (FrontPanel.hpp), the fake station too
// (tui/fake_station.cpp), tests/signals_test.cpp goes through every row of plans/jbc_user_feedback/PLAN.md.
//
//   LED      may I solder, may I touch it?      display   which tool, how hot?      buzzer   what is missed by looking elsewhere
#include "Cartridge.hpp"
#include "TipGuard.hpp"
#include "TipReading.hpp"
#include "remote/Front.hpp"
#include "remote/Outputs.hpp"
#include "remote/Protocol.hpp"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <optional>

struct Signals {
    using Ms    = std::chrono::milliseconds;
    using Centi = TipReading::Centi;
    using Led   = Front::Led;
    using Sound = Front::Sound;
    using State = Protocol::State;

    static constexpr Ms period{50};

    static constexpr Centi readyWithin = TipReading::degrees(10);
    /// ... for this long: a tip pulled out reads anything for a moment (360 °C seen, from 33), until Er10 says so.
    static constexpr Ms readySteady{300};
    /// Ready stays through a joint: this much below the setpoint it is heating up again.
    static constexpr Centi readyLost = TipReading::degrees(30);
    static constexpr Centi touchable = TipReading::degrees(50);
    /// Without a reading (the 1 h switch-off stops the conversions) a tip that was hot is called hot for this long. A C245 in open
    /// air was below 50 °C after 4 min; a C470 is ~4 times as heavy.
    static constexpr Ms hotFor{std::chrono::minutes{15}};

    static constexpr Ms  knobShows{5'000};    // a turned knob that nobody pressed
    static constexpr Ms  pressShows{1'500};   // the new setpoint after the press
    static constexpr Ms  nameShows{900};      // "CH2", then "245"
    static constexpr Ms  askingShows{3'000};
    static constexpr Ms  standbyWarning{30'000};
    static constexpr Ms  endWarningShows{3'000};
    static constexpr Ms  failedAgain{3'000};
    static constexpr int failedTimes = 3;

    /// The station as it is now.
    struct Now {
        Ms                at{};   // since the boot
        State             state{State::init};
        Centi             tip{};           // tweezers: the colder arm
        bool              reading{true};   // the tip is being read
        Centi             setpoint{};      // what the loop regulates to
        std::uint16_t     knob{};          // °C
        std::uint16_t     solder{};        // °C, the stored one
        TipFault          fault{TipFault::none};
        std::uint8_t      selected{1};   // 1..3, or Protocol::tweezers
        Protocol::Socket  socket{Protocol::Socket::unknown};
        Protocol::Socket  armB{Protocol::Socket::unknown};
        Cartridge::Type   type{Cartridge::Type::unknown};
        bool              transformerHot{false};
        std::optional<Ms> standbyIn{};   // only where it runs down
        Ms                endIn{};       // the 1 h switch-off; 0: it came
    };

    struct Out {
        Front::Shown shown{};
        Sound        sound{Sound::none};   // begins now
    };

    Out update(Now const& n) {
        using Protocol::Socket;
        bool const asking = n.selected == Protocol::tweezers && n.type == Cartridge::Type::unknown;
        // tweezers with one arm empty are something in J9
        bool const two   = n.selected == Protocol::tweezers;
        bool const tool  = n.socket == Socket::tool || (two && n.armB == Socket::tool);
        bool const empty = n.socket == Socket::empty && !(two && n.armB == Socket::tool);
        bool const ended = n.endIn <= Ms{} || (n.state == State::shutdown && !latches(n.fault));

        if(n.reading && !empty) { smooth(n); }   // an open input reads anything
        if(n.knob != lastKnob_) {
            if(started_ && n.knob != n.solder) { knobUntil_ = n.at + knobShows; }
            lastKnob_ = n.knob;
        }
        if(n.solder != lastSolder_) {
            if(started_) { pressUntil_ = n.at + pressShows; }
            lastSolder_ = n.solder;
        }

        Out o{};
        found(n, tool && !asking, empty, o);
        if(!tool || !asking) {
            askingSince_.reset();
        } else if(!askingSince_) {
            askingSince_ = n.at;
        }
        bool const lost = askingSince_ && n.at - *askingSince_ >= askingShows;

        // Er10 is an open input: the connector is empty, or one arm of the tweezers. Er4 in an empty one: a handle without a tip
        bool const open = n.fault == TipFault::jumping || (n.fault == TipFault::overRange && empty);
        TipFault const fault = open ? TipFault::none : n.fault;
        ready(n, tool && !asking && !ended && n.fault == TipFault::none, o);
        warnings(n, tool && !ended, o);
        faults(n, fault, ended, o);

        o.shown  = show(n, fault, tool && !asking, empty, lost, ended);
        started_ = true;
        return o;
    }

    [[nodiscard]] bool isReady() const { return ready_; }

private:
    static constexpr Front::Text number(std::int32_t v) {
        v                = std::clamp<std::int32_t>(v, 0, 999);
        auto const digit = [](std::int32_t d) { return static_cast<char>('0' + d); };
        return {v >= 100 ? digit(v / 100) : ' ', v >= 10 ? digit(v / 10 % 10) : ' ', digit(v % 10)};
    }

    static constexpr Front::Text faultText(TipFault f) {
        auto const code = static_cast<unsigned>(f);
        auto const at   = [](unsigned d) { return static_cast<char>('0' + d); };
        return code < 10 ? Front::Text{'E', 'r', at(code)}
                         : Front::Text{'E', at(code / 10U % 10U), at(code % 10U)};
    }

    static constexpr Front::Text typeText(Cartridge::Type t) {
        switch(t) {
        case Cartridge::Type::unknown: break;
        case Cartridge::Type::c245:    return Front::Text{'2', '4', '5'};
        case Cartridge::Type::c470:    return Front::Text{'4', '7', '0'};
        case Cartridge::Type::c120:    return Front::Text{'1', '2', '0'};
        }
        return {'-', '-', '-'};
    }

    /// The reading for the eye: a mean over ~0.4 s, a new number four times a second and not for less than 1 °C.
    void smooth(Now const& n) {
        if(!smoothed_ || TipReading::distance(n.tip, mean_) > TipReading::degrees(100)) {
            mean_  = n.tip;
            shown_ = TipReading::count(mean_) / 100;
        }
        smoothed_ = true;
        mean_ += (n.tip - mean_) / 8;
        if(mean_ >= touchable) { hotSeen_ = n.at; }
        if(n.at < nextNumber_) { return; }
        nextNumber_ = n.at + Ms{250};
        if(std::abs(TipReading::count(mean_) - (shown_ * 100 + 50)) >= 100) {
            shown_ = TipReading::count(mean_) / 100;
        }
    }

    /// Plugged in, or another connector: its number, then the cartridge once it has a name.
    void found(Now const& n,
               bool       known,
               bool       empty,
               Out&       o) {
        auto const c = Protocol::connector(n.selected);
        if(empty || c != foundIn_) {
            foundIn_   = 0;
            typeShown_ = Cartridge::Type::unknown;
        }
        if(known && foundIn_ == 0) {
            foundIn_   = c;
            nameUntil_ = n.at + nameShows;
            o.sound    = Sound::found;
        }
        if(foundIn_ != 0 && n.type != Cartridge::Type::unknown && n.type != typeShown_) {
            typeShown_ = n.type;
            typeFrom_  = std::max(n.at, nameUntil_);
        }
    }

    void ready(Now const& n,
               bool       heats,
               Out&       o) {
        if(!heats || n.state != State::solder) {
            ready_ = false;
            thereSince_.reset();
            return;
        }
        if(ready_) {
            ready_ = mean_ > n.setpoint - readyLost;
            return;
        }
        if(mean_ < n.setpoint - readyWithin || n.setpoint <= touchable) {
            thereSince_.reset();
            return;
        }
        if(!thereSince_) { thereSince_ = n.at; }
        if(n.at - *thereSince_ >= readySteady) {
            ready_ = true;
            thereSince_.reset();
            o.sound = Sound::ready;
        }
    }

    void warnings(Now const& n,
                  bool       tool,
                  Out&       o) {
        bool const soon
          = tool && n.state == State::solder && n.standbyIn && *n.standbyIn <= standbyWarning;
        if(soon && !standbySoon_) { o.sound = Sound::standbySoon; }
        standbySoon_ = soon;

        std::uint8_t const minutes = n.endIn <= Ms{}                    ? std::uint8_t{0}
                                   : n.endIn <= std::chrono::minutes{1} ? std::uint8_t{1}
                                   : n.endIn <= std::chrono::minutes{5} ? std::uint8_t{5}
                                                                        : std::uint8_t{60};
        if(minutes < endMinutes_ && minutes != 0) {
            o.sound   = Sound::endSoon;
            endUntil_ = n.at + endWarningShows;
        }
        endMinutes_ = minutes;
    }

    void faults(Now const& n,
                TipFault   fault,
                bool       ended,
                Out&       o) {
        bool const failed = latches(fault) || ended;
        if(failed && !failed_) {
            failedLeft_ = ended ? 1 : failedTimes;
            failedNext_ = n.at;
        }
        failed_ = failed;
        if(failed && failedLeft_ > 0 && n.at >= failedNext_) {
            --failedLeft_;
            failedNext_ = n.at + failedAgain;
            o.sound     = Sound::failed;
        }
        if(!failed && fault != TipFault::none && fault != lastFault_) { o.sound = Sound::held; }
        lastFault_ = fault;
    }

    [[nodiscard]] Front::Shown show(Now const& n,
                                    TipFault   fault,
                                    bool       known,
                                    bool       empty,
                                    bool       lost,
                                    bool       ended) const {
        using Protocol::Socket;
        auto const         c = Protocol::connector(n.selected);
        Front::Text const  channel{'C', 'H', static_cast<char>('0' + c)};
        std::uint8_t const point = static_cast<std::uint8_t>(1U << (c - 1U));
        // the second half of the text's turn: a word and the temperature share the digits
        bool const word = (n.at / Ms{1'000}) % 3 == 0;
        // tweezers: their connector's point blinks
        bool const tweezers = n.type == Cartridge::Type::c120 && (n.at / Ms{250}) % 2 != 0;

        auto const with = [&](Front::Text text, Led led, bool blink = false) {
            return Front::Shown{.text   = text,
                                .points = tweezers ? std::uint8_t{0} : point,
                                .blink  = blink,
                                .led    = led};
        };
        constexpr Front::Text dashes{'-', '-', '-'};
        constexpr Front::Text hotText{'h', 'o', 't'};
        constexpr Front::Text offText{'O', 'F', 'F'};
        auto const            temperature = number(shown_);

        if(latches(fault)) { return with(faultText(fault), Led::failed, true); }
        if(ended) {
            bool const hot = hotSeen_ && n.at - *hotSeen_ < hotFor;
            return with(hot && word ? hotText : offText, hot ? Led::hot : Led::ended);
        }
        // a hand on the knob sees what it does
        if(n.at < knobUntil_ && n.knob != n.solder) { return with(number(n.knob), ledOf(n), true); }
        if(n.at < pressUntil_) { return with(number(n.solder), ledOf(n)); }
        if(fault != TipFault::none) { return with(faultText(fault), Led::warning, true); }
        if(lost) {
            if(n.socket == Socket::empty) { return with({'E', '-', 'A'}, Led::warning, true); }
            if(n.armB == Socket::empty) { return with({'E', '-', 'b'}, Led::warning, true); }
            return with(channel, Led::warning, true);
        }
        if(empty) { return with(dashes, Led::empty); }
        if(foundIn_ != 0 && n.at < nameUntil_) { return with(channel, Led::found); }
        if(typeShown_ != Cartridge::Type::unknown && n.at < typeFrom_ + nameShows) {
            return with(typeText(typeShown_), Led::found);
        }
        if(!known) { return with(dashes, Led::empty); }   // J9: not yet
        if(n.at < endUntil_) {
            return with({' ', static_cast<char>('0' + endMinutes_), 'n'}, Led::warning);
        }
        if(n.transformerHot) {
            return with(word ? Front::Text{'t', 'r', 'A'} : temperature, Led::warning);
        }
        switch(n.state) {
        case State::sleep: return with(word ? Front::Text{'S', 'L', 'P'} : temperature, Led::sleep);
        case State::remove: return with(dashes, Led::changing);
        case State::standby:
            if(mean_ >= touchable) { return with(word ? hotText : temperature, Led::hot); }
            return with(offText, Led::off);
        case State::init:
        case State::solder:
        case State::shutdown: break;
        }
        return with(temperature, ledOf(n));
    }

    [[nodiscard]] Led ledOf(Now const& n) const {
        if(n.state == State::sleep) { return Led::sleep; }
        if(standbySoon_) { return Led::warning; }
        return ready_ ? Led::ready : Led::heating;
    }

    bool              started_{false};
    bool              smoothed_{false};
    Centi             mean_{};
    std::int32_t      shown_{};
    Ms                nextNumber_{};
    std::optional<Ms> hotSeen_{};
    std::uint16_t     lastKnob_{};
    std::uint16_t     lastSolder_{};
    Ms                knobUntil_{};
    Ms                pressUntil_{};
    std::uint8_t      foundIn_{};   // the connector of the tool last found, 0: none
    Ms                nameUntil_{};
    Cartridge::Type   typeShown_{Cartridge::Type::unknown};
    Ms                typeFrom_{};
    std::optional<Ms> askingSince_{};
    bool              ready_{false};
    std::optional<Ms> thereSince_{};   // at the setpoint, not yet for readySteady
    bool              standbySoon_{false};
    std::uint8_t      endMinutes_{60};
    Ms                endUntil_{};
    bool              failed_{false};
    int               failedLeft_{};
    Ms                failedNext_{};
    TipFault          lastFault_{TipFault::none};
};

/// Plays one tune at a time, a newer one in place of the one that sounds. Polled; `at` as Signals::Now::at.
struct Player {
    using Ms = std::chrono::milliseconds;

    constexpr void play(Front::Sound s,
                        Ms           at) {
        if(s == Front::Sound::none) { return; }
        tune_  = Front::tune(s);
        next_  = 0;
        until_ = at;
    }

    /// The pitch to sound from now on when it changes (0: silence).
    constexpr std::optional<Front::Hertz> turn(Ms at) {
        if(at < until_) { return std::nullopt; }
        if(next_ < tune_.size()) {
            auto const& n = tune_[next_++];
            until_        = at + n.length;
            sounding_     = n.pitch != Front::Hertz{};
            return n.pitch;
        }
        if(!sounding_) { return std::nullopt; }
        sounding_ = false;
        return Front::Hertz{};
    }

private:
    std::span<Front::Note const> tune_{};
    std::size_t                  next_{};
    Ms                           until_{};
    bool                         sounding_{false};
};
