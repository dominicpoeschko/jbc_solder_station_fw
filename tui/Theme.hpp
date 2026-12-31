#pragma once
// jbc_tui's colours and looks: the uc_log printer window's (Kvasir_SDK/uc_log/host/uc_log/printer/rtx/Theme.hpp and
// Look.hpp, kvasir-printer rtxui-design.md "one design language, one colour theme") - the same colour names and
// values, put into each template at compile time, and the same look for frames, heads, buttons, tabs and rows.
//
// A style names a colour by what it is for, `var(--action)`; `viewOf<parts...>` joins a component's template from its
// parts and puts the colours in. Not RTXUI's own custom properties: RTXUI copies those into every element that
// inherits them (uc_log measured a frame's digest 1.1 -> 4.0 ms). A name the theme lacks does not compile.
#include <algorithm>
#include <array>
#include <cstddef>
#include <string_view>

namespace Tui::Look {

struct ThemeColour {
    std::string_view name;   // as a template writes it: var(--name)
    std::string_view colour;
};

inline constexpr std::array<ThemeColour, 31> theme{
  {
   // surfaces, the darkest first (uc_log's)
    {"bg", "rgb(18, 20, 25)"},             // the window, under every frame
    {"surface", "rgb(24, 27, 34)"},        // a head, the key line, the dialog
    {"raised", "rgb(30, 34, 43)"},         // a tab, a switch that is off
    {"field", "rgb(40, 44, 54)"},          // the dialog's field
    {"marked", "rgb(44, 58, 92)"},         // the marked row
    {"hover-row", "rgb(60, 66, 80)"},      // a row or a tab under the mouse
    {"border", "rgb(62, 70, 88)"},         // the frames
    {"backdrop", "rgba(0, 0, 0, 0.45)"},   // the window behind the dialog
    // text
    {"bright", "white"},
   {"text", "rgb(205, 210, 218)"},
   {"muted", "rgb(160, 166, 178)"},
   {"dim", "rgb(110, 116, 128)"},
   {"faint", "rgb(80, 86, 98)"},
   {"ink", "rgb(16, 18, 23)"},   // on a light fill: under the mouse, on, a key cap
    // what a colour says
    {"accent", "rgb(110, 190, 230)"},   // titles, legends, the open tab, a switch that is on
    {"hover", "rgb(235, 190, 90)"},     // a button under the mouse
    {"key", "rgb(235, 190, 90)"},       // a key that does the same
    {"action", "rgb(42, 78, 124)"},     // a button that does something
    {"go", "rgb(30, 96, 60)"},          // ... that starts or releases
    {"danger",
     "rgb(120, 36, 36)"},   // ... that destroys or drives the heater; the debug page's marks
    {"ok", "rgb(110, 205, 130)"},
   {"warn", "rgb(235, 190, 90)"},
   {"bad", "rgb(245, 95, 85)"},
   {"warn-fill", "rgb(92, 72, 24)"},
   {"warn-text", "rgb(255, 220, 130)"},
   {"ok-fill", "rgb(26, 64, 42)"},
   {"ok-text", "rgb(140, 230, 160)"},
   // the station's own
    {"hot", "rgb(255, 123, 54)"},       // the tip's line and a hot tip; tweezers: arm A
    {"arm-b", "rgb(225, 120, 215)"},    // tweezers' arm B
    {"set", "rgb(110, 190, 230)"},      // the setpoint's line
    {"remove", "rgb(163, 113, 247)"},   // the REMOVED state
  }
};

// not constexpr: a template naming a colour the theme does not have fails to compile here
void noSuchThemeColour();

consteval std::size_t themedSize(std::string_view text) {
    constexpr std::string_view open{"var(--"};
    std::size_t                size = 0;
    for(std::size_t i = 0; i < text.size();) {
        if(text.substr(i, open.size()) != open) {
            ++size;
            ++i;
            continue;
        }
        auto const end  = text.find(')', i);
        auto const name = text.substr(i + open.size(), end - i - open.size());
        auto const it   = std::ranges::find(theme, name, &ThemeColour::name);
        size += it == theme.end() ? end + 1 - i : it->colour.size();
        i = end + 1;
    }
    return size;
}

template<std::size_t Size>
struct Themed {
    std::array<char, Size> text{};

    [[nodiscard]] constexpr std::string_view view() const { return {text.data(), Size}; }
};

template<std::size_t Size>
consteval Themed<Size> themed(std::string_view text) {
    constexpr std::string_view open{"var(--"};
    Themed<Size>               out;
    std::size_t                at = 0;
    for(std::size_t i = 0; i < text.size();) {
        if(text.substr(i, open.size()) != open) {
            out.text[at++] = text[i++];
            continue;
        }
        auto const end  = text.find(')', i);
        auto const name = text.substr(i + open.size(), end - i - open.size());
        auto const it   = std::ranges::find(theme, name, &ThemeColour::name);
        if(it == theme.end()) { noSuchThemeColour(); }
        for(char const c : it->colour) { out.text[at++] = c; }
        i = end + 1;
    }
    return out;
}

template<std::size_t N>
consteval std::string_view sourceOf(std::array<char,
                                               N> const& joined) {
    return {joined.data(), N - 1};
}

template<std::size_t... N>
consteval auto joinTexts(char const (&... parts)[N]) {
    std::array<char, (N + ...) - sizeof...(N) + 1> out{};
    std::size_t                                    at  = 0;
    auto const                                     add = [&](auto const& part, std::size_t size) {
        for(std::size_t i = 0; i + 1 < size; ++i) { out.at(at++) = part[i]; }
    };
    (add(parts, N), ...);
    return out;
}

template<auto const&... Parts>
inline constexpr auto joinedOf = joinTexts(Parts...);

template<auto const&... Parts>
inline constexpr auto themedOf
  = themed<themedSize(sourceOf(joinedOf<Parts...>))>(sourceOf(joinedOf<Parts...>));

/// A component's template as RTXUI reads it: `Parts` (char arrays: the template with its open `<style>`, then the
/// looks it uses, styleEnd last) joined, the theme's colours put in.
template<auto const&... Parts>
inline constexpr std::string_view viewOf = themedOf<Parts...>.view();

// -- the looks -------------------------------------------------------------------------------------------------------

// a card: a rounded frame with its title in the top border (as uc_log's boxes), no background of its own (the window's
// is painted once: an opaque fill resets every cell it covers). Rows are one line each, a key column and a value.
inline constexpr char cardLooks[] = R"css(
  .card { position: relative; flex-shrink: 0; }
  .frame { display: flex; flex-direction: column; border: round; border-color: var(--border); padding: 0 1;
           overflow: hidden; color: var(--text); }
  .legend { position: absolute; top: 0; left: 2; z-index: 1; padding: 0 1; white-space: pre; font-weight: bold;
            background-color: var(--bg); color: var(--accent); user-select: none; }
  .legend.debug { background-color: var(--danger); color: var(--bright); }
  .line { display: flex; height: 1; flex-shrink: 0; width: 100%; min-width: 0; white-space: pre; overflow: hidden; }
  .k { width: 16; flex-shrink: 0; color: var(--muted); }
  .v { flex-grow: 1; min-width: 0; overflow: hidden; }
  .wrap { white-space: pre-wrap; flex-shrink: 0; }
  .fill { flex-grow: 1; }
  .muted { color: var(--muted); }
  .dim { color: var(--dim); }
  .good { color: var(--ok); }
  .warn { color: var(--warn); font-weight: bold; }
  .bad { color: var(--bad); font-weight: bold; }
  .hot { color: var(--hot); }
  .set { color: var(--set); }
  .arm-b { color: var(--arm-b); }
  .label { color: var(--accent); font-weight: bold; }
  .hidden { display: none; }
)css";

// buttons that look like buttons (uc_log Form.hpp): filled, white on the action colour, amber under the mouse, the key
// that does the same in amber; go (green), danger (red); a switch off dim, on filled as the open tab. RTXUI's own
// button is washed out (opacity 0.85): every rule sets 1. A row of them wraps rather than widen its box.
inline constexpr char buttonLooks[] = R"css(
  .tools { display: flex; flex-wrap: wrap; flex-shrink: 0; width: 100%; min-width: 0; white-space: pre; }
  button { flex-shrink: 0; white-space: pre; margin-right: 1; padding: 0 1; opacity: 1; user-select: none;
           background-color: var(--action); color: var(--bright); }
  button:hover { background-color: var(--hover); color: var(--ink); opacity: 1; }
  button .key { color: var(--key); }
  button:hover .key, button.on .key, button.armed .key { color: var(--ink); }
  button.go { background-color: var(--go); }
  button.danger { background-color: var(--danger); }
  button.armed { background-color: var(--warn); color: var(--ink); font-weight: bold; }
  button.toggle { background-color: var(--raised); color: var(--dim); }
  button.toggle.on { background-color: var(--accent); color: var(--ink); font-weight: bold; }
  button.toggle.hi { background-color: var(--hot); color: var(--ink); font-weight: bold; }
  button.toggle.lo { background-color: var(--accent); color: var(--ink); font-weight: bold; }
  button.go:hover, button.danger:hover, button.toggle:hover, button.toggle.on:hover, button.toggle.hi:hover,
  button.toggle.lo:hover { background-color: var(--hover); color: var(--ink); }
)css";

// a list whose rows a click picks (the tunables, the outputs): the whole row is the hit area, hover shows it, the
// marked one has the bar
inline constexpr char rowLooks[] = R"css(
  .pick { display: flex; height: 1; flex-shrink: 0; width: 100%; min-width: 0; white-space: pre; overflow: hidden;
          user-select: none; }
  .pick:hover { background-color: var(--hover-row); }
  .pick.marked { background-color: var(--marked); font-weight: bold; }
  .pick.dimmed { color: var(--dim); }
)css";

// the last part of a template whose own text left its style open
inline constexpr char styleEnd[] = "</style>\n";

}   // namespace Tui::Look
