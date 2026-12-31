#pragma once
// The tools card of jbc_tui as text (Protocol::Tools): what is plugged in where, what the station knows about it, and which
// connector a click may switch to. No screen, no clock: tests/tui_model_test.cpp.
#include "remote/Outputs.hpp"
#include "remote/Protocol.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <format>
#include <string>
#include <string_view>

namespace Tui {

/// The board's name of the connector a selection is plugged in.
constexpr std::string_view connectorName(std::uint8_t selection) {
    constexpr std::array<std::string_view, Protocol::channels> names{"J11", "J10", "J9"};
    return names[Protocol::connector(selection) - 1U];
}

struct ToolRow {
    std::uint8_t selection{};   ///< the connector a click selects
    std::string  where;         ///< "CH1 J11"
    std::string  what;          ///< "C245", "empty", "a tool"
    std::string  detail;
    std::string  cls;   ///< "good" heated or fine, "warn", "dim", ""
    bool         selected{};
};

/// "12.1 A".
inline std::string amps(Protocol::MilliAmps16 i) {
    auto const a = i.in<double>(Protocol::si::ampere);
    return std::format("{:.1f} A", a.numerical_value_in(Protocol::si::ampere));
}

namespace Detail {
    inline std::string celsius(Protocol::DeciDegC t) {
        return std::format("{:.0f} °C",
                           t.in<double>(Protocol::si::degree_Celsius)
                             .numerical_value_in(Protocol::si::degree_Celsius));
    }

    inline void selectedRow(ToolRow&               r,
                            Protocol::Tools const& t) {
        using Protocol::Socket;
        auto const own = t.sockets[Protocol::connector(t.selected) - 1U];
        if(t.selected == Protocol::tweezers) {
            bool const a = own == Socket::tool;
            bool const b = t.armB == Socket::tool;
            if(a && b && t.type == Cartridge::Type::c120) {
                r.what   = "tweezers 2x C120";
                r.detail = "24 V, told by its diodes";
                r.cls    = "good";
            } else if(own == Socket::empty && t.armB == Socket::empty) {
                r.what = "empty";
                r.cls  = "dim";
            } else if(own == Socket::unknown || t.armB == Socket::unknown || (a && b)) {
                r.what = "checking";
                r.cls  = "dim";
            } else {
                r.what   = a ? "arm B open" : "arm A open";
                r.detail = "a tip is missing or loose";
                r.cls    = "warn";
            }
            return;
        }
        if(own != Socket::tool) {
            r.what = own == Socket::empty ? "empty" : "checking";
            r.cls  = "dim";
            return;
        }
        r.cls            = "good";
        auto const* volt = t.supply48 ? "48 V" : "24 V";
        if(t.type == Cartridge::Type::unknown) {
            r.what   = "a tool";
            r.detail = "24 V, its type shows at the first heat";
            return;
        }
        r.what   = Cartridge::name(t.type);
        r.detail = std::format("{}, told by {}", volt, amps(t.namedBy));
    }
}   // namespace Detail

/// One row a connector: J11, J10, J9 (one tip or tweezers: the station finds out).
inline std::array<ToolRow,
                  Protocol::channels>
toolRows(Protocol::Tools const& t) {
    using Protocol::Socket;
    std::array<ToolRow, Protocol::channels> rows;
    auto const                              own     = Protocol::connector(t.selected);
    bool const                              ownTool = t.sockets[own - 1U] == Socket::tool;
    for(std::uint8_t c = 1; c <= Protocol::channels; ++c) {
        auto& r     = rows[c - 1U];
        r.selection = c;
        r.where     = std::format("CH{} {}", c, connectorName(c));
        r.selected  = c == own;
        if(r.selected) {
            Detail::selectedRow(r, t);
            continue;
        }
        r.cls = "dim";
        if(t.sockets[c - 1U] == Socket::tool) {
            r.cls  = "warn";
            r.what = "a tool";
            r.detail
              = Detail::celsius(t.readings[c - 1U])
              + (ownTool ? ", pull it: it would be heated too" : ", not heated: not selected");
            continue;
        }
        r.what = t.sockets[c - 1U] == Socket::unknown ? "?" : "empty";
    }
    return rows;
}

/// What a second click on a connector does: a tool there starts to heat.
inline std::string selectionWarning(std::uint8_t connector) {
    return std::format("again: CH{} is selected, a tool there heats", connector);
}

/// Tools in two connectors and none in the selected one: the station does not choose.
inline bool undecided(Protocol::Tools const& t) {
    using Protocol::Socket;
    auto const own = Protocol::connector(t.selected);
    return t.sockets[own - 1U] == Socket::empty && std::ranges::count(t.sockets, Socket::tool) > 1;
}

/// "tools selected=2 J11=empty J10=tool J9=tool:27.0 armB=- type=C245 supply=24 named=12100" (--dump).
inline std::string toolsLine(Protocol::Tools const& t) {
    using Protocol::Socket;
    auto const name = [](Socket s) {
        return s == Socket::tool ? "tool" : s == Socket::empty ? "empty" : "-";
    };
    std::string text = std::format("tools selected={}", t.selected);
    for(std::uint8_t c = 1; c <= Protocol::channels; ++c) {
        text += std::format(" {}={}", connectorName(c), name(t.sockets[c - 1U]));
        if(t.sockets[c - 1U] == Socket::tool && c != Protocol::connector(t.selected)) {
            text += std::format(":{:.1f}",
                                t.readings[c - 1U]
                                  .in<double>(Protocol::si::degree_Celsius)
                                  .numerical_value_in(Protocol::si::degree_Celsius));
        }
    }
    return text
         + std::format(" armB={} type={} supply={} named={}",
                       name(t.armB),
                       Cartridge::name(t.type),
                       t.supply48 ? 48 : 24,
                       t.namedBy.numerical_value_in(Protocol::si::milli<Protocol::si::ampere>));
}

}   // namespace Tui
