#pragma once
// A command against the tunables, without hardware: what the firmware's Remote, the host's fake
// station and the tests all run. The caller does the effects the Outcome names.
#include "Protocol.hpp"
#include "Tunables.hpp"

#include <algorithm>
#include <cstddef>
#include <variant>

namespace Remote {

struct Outcome {
    Protocol::Ack ack;
    bool          changed{};         ///< a tunable changed: apply them, send Tunables
    bool          solderChanged{};   ///< the solder temperature changed: show it, store it
    bool          clearCounters{};
    bool          sendAll{};   ///< Get: Tunables, Status and Diagnostics
    bool store{};   ///< StoreTunables: write them to the EEPROM emulation, then Ack and Tunables
    bool
      force{};   ///< ForceOutputs: drive forceMask to forceValues for forceHold (mask 0: release)
    std::uint16_t      forceMask{};
    std::uint16_t      forceValues{};
    Protocol::Millis16 forceHold{};
    /// SetCalibration, in range: convert with `calibration` from now on and write it to its record
    bool                    calibrate{};
    TipReading::Calibration calibration{TipReading::defaultCalibration};
};

/// `latched`: the station sits in its safety latch; it answers, but changes nothing.
constexpr Outcome handle(Protocol::Command const& command,
                         Values&                  values,
                         bool                     latched) {
    using Code       = Protocol::Ack::Code;
    auto const seqOf = [](auto const& c) { return c.seq; };
    Outcome    out{
      .ack = {.seq = std::visit(seqOf, command), .code = Code::ok}
    };

    if(auto const* get = std::get_if<Protocol::Get>(&command)) {
        static_cast<void>(get);
        out.sendAll = true;
        return out;
    }
    if(latched) {
        out.ack.code = Code::refused;
        return out;
    }
    if(auto const* set = std::get_if<Protocol::SetTunable>(&command)) {
        // the variant's index is the tunable's (aglio refuses a frame with an index past them)
        visitAt(set->value.index(), [&](auto idx) {
            auto const asked = *std::get_if<idx>(&set->value);
            auto const value = clampTo<idx>(asked);
            if(value != asked) { out.ack.code = Code::clamped; }
            if(at<idx>(values) != value) {
                at<idx>(values)   = value;
                out.changed       = true;
                out.solderChanged = idx == solder;
            }
        });
        return out;
    }
    if(std::holds_alternative<Protocol::ResetTunables>(command)) {
        forEach([&](auto idx) {
            auto const fresh = info<idx>().fallback;
            if(idx == solder || at<idx>(values) == fresh) { return; }
            at<idx>(values) = fresh;
            out.changed     = true;
        });
        return out;
    }
    if(std::holds_alternative<Protocol::StoreTunables>(command)) {
        out.store = true;
        return out;
    }
    if(auto const* f = std::get_if<Protocol::ForceOutputs>(&command)) {
        if((f->mask & ~Protocol::allOutputs) != 0) {
            out.ack.code = Code::badIndex;   // an output this board does not have
            return out;
        }
        out.force       = true;
        out.forceMask   = f->mask;
        out.forceValues = static_cast<std::uint16_t>(f->values & f->mask);
        out.forceHold   = std::min(f->hold, Protocol::maxForce);
        if(f->hold > Protocol::maxForce) { out.ack.code = Code::clamped; }
        return out;
    }
    if(auto const* c = std::get_if<Protocol::SetCalibration>(&command)) {
        // not clamped: a calibration outside what the front end can be is a measurement gone wrong, not a value to
        // round to the nearest one allowed
        if(!TipReading::valid(c->calibration)) {
            out.ack.code = Code::outOfRange;
            return out;
        }
        out.calibrate   = true;
        out.calibration = c->calibration;
        return out;
    }
    out.clearCounters = true;   // ClearCounters
    return out;
}

}   // namespace Remote
