#pragma once
// The front of the station: every Signals::period the state goes through Signals.hpp and what comes out to the LED, the digits and the
// buzzer. It only reads the heater's side. Main loop.
#include "ApplicationConfig.hpp"
#include "Buzzer.hpp"
#include "Signals.hpp"
#include "TimingConfig.hpp"

#include <algorithm>
#include <chrono>
#include <cstdint>

template<typename Clock, typename App>
struct FrontPanel {
    using Ms = Signals::Ms;

    /// `ended`: the 1 h switch-off came, nothing is read any more.
    void turn(App&                   app,
              Protocol::Tools const& tools,
              Protocol::Loudness     loudness,
              bool                   ended) {
        auto const now = Clock::now();
        if(auto const pitch = player_.turn(at_ + since(now))) { Buzzer::sound(*pitch, loudness_); }
        if(now < next_) { return; }
        next_ = now + Signals::period;
        // the division of the 48 MHz ticks only here, 20 times a second
        at_   = std::chrono::duration_cast<Ms>(now - typename Clock::time_point{});
        from_ = now;

        if(loudness != loudness_) {
            bool const on = started_ && loudness != Protocol::silent;
            loudness_     = loudness;
            if(on) { player_.play(Front::Sound::on, at_); }
        }
        started_       = true;
        auto const out = signals_.update(state(app, tools, now, ended));
        if(out.sound != Front::Sound::none) {
            player_.play(out.sound, at_);
            app.sound_ = out.sound;
        }
        if(out.shown.led != app.shown_.led || !lit_) {
            lit_ = true;
            app.ledDriver.template set<typename App::Rgb::Colour>(colour(out.shown.led));
        }
        app.shown_ = out.shown;
        app.display.show(out.shown);
    }

private:
    /// Since the last update, at most two periods: a short division (the notes are timed by it).
    [[nodiscard]] Ms since(typename Clock::time_point now) const {
        constexpr auto most
          = std::chrono::duration_cast<typename Clock::duration>(2 * Signals::period);
        auto const d  = std::min(now - from_, most);
        using Short   = std::chrono::duration<std::uint32_t, typename Clock::duration::period>;
        using ShortMs = std::chrono::duration<std::uint32_t, std::milli>;
        return std::chrono::duration_cast<ShortMs>(Short{static_cast<std::uint32_t>(d.count())});
    }

    static constexpr typename App::Rgb::Colour::Value colour(Front::Led led) {
        auto const l = Front::light(led);
        return {
          .r     = l.r,
          .g     = l.g,
          .b     = l.b,
          .flash = {.period = l.period, .on = l.on, .rise = l.rise, .fall = l.fall}
        };
    }

    Signals::Now state(App&                       app,
                       Protocol::Tools const&     tools,
                       typename Clock::time_point now,
                       bool                       ended) const {
        auto&        h = app.heaterManager;
        Signals::Now n{};
        n.at      = at_;
        n.state   = static_cast<Protocol::State>(app.state());
        n.reading = !ended;
        n.tip     = h.temp();
        if(auto const arms = h.armsNow()) { n.tip = std::min(arms->a, arms->b); }
        n.setpoint = h.setPoint;
        n.knob     = app.preSetTemp_;
        n.solder   = App::knobCount(app.solderTemp_);
        n.fault    = h.fault();
        n.selected
          = h.channel;   // the tools report comes 10 times a second, the first one after the first turn
        n.socket         = tools.selected == h.channel
                           ? tools.sockets[Protocol::connector(tools.selected) - 1U]
                           : Protocol::Socket::unknown;
        n.armB           = tools.armB;
        n.type           = tools.type;
        n.transformerHot = h.inhibited.load(std::memory_order_relaxed);
        if(auto const standby = app.standbyAt()) {
            n.standbyIn = std::chrono::duration_cast<Ms>(*standby - now);
        }
        n.endIn = ended ? Ms{} : std::chrono::duration_cast<Ms>(timingConfig::maxRuntime) - at_;
        return n;
    }

    Signals                    signals_{};
    Player                     player_{};
    typename Clock::time_point next_{};
    typename Clock::time_point from_{};
    Ms                         at_{};
    Protocol::Loudness         loudness_{Protocol::silent};
    bool                       started_{false};
    bool                       lit_{false};
};
