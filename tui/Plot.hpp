#pragma once
// The remote's graphs as text: braille lines (2x4 dots a cell) of the tips' temperature over their setpoint, and of the
// power, the current, the duty and the PID's output - plain functions over Model's history, so the tests can look at them
// without a screen. A chart row comes as runs of one style each, which the screen colours: "tip" (the one tip, or arm
// A), "arm-b", "set" or "". Two curves in one cell take turns, cell by cell, so both stay visible.
#include "Model.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace Tui {

struct Run {
    std::string text;
    std::string style;   ///< "tip", "arm-b", "set" or "" (empty space)

    bool operator==(Run const&) const = default;
};

struct ChartRow {
    std::string      axis;   ///< the left label, padded to AxisWidth
    std::vector<Run> runs;
};

struct Chart {
    std::vector<ChartRow> rows;
    double                low{};
    double                high{};
};

inline constexpr std::size_t axisWidth = 6;

namespace Detail {
    /// One cell's braille dot bit for dot column `dx` (0, 1) and dot row `dy` (0 top .. 3 bottom).
    constexpr std::uint8_t brailleBit(std::size_t dx,
                                      std::size_t dy) {
        constexpr std::array<std::array<std::uint8_t, 4>, 2> bits{
          {{0x01, 0x02, 0x04, 0x40}, {0x08, 0x10, 0x20, 0x80}}
        };
        return bits[dx][dy];
    }

    /// U+2800 + bits as UTF-8.
    inline std::string braille(std::uint8_t bits) {
        auto const cp = 0x2800U + bits;
        return {static_cast<char>(0xE0U | (cp >> 12U)),
                static_cast<char>(0x80U | ((cp >> 6U) & 0x3FU)),
                static_cast<char>(0x80U | (cp & 0x3FU))};
    }

    /// The last `window` of `size` samples reduced to `columns` values (each the mean of its bucket's `get(index)`, NaN:
    /// none), oldest first; columns without a value are NaN (the history is shorter than the window).
    template<typename Get>
    std::vector<double> buckets(std::size_t size,
                                std::size_t window,
                                std::size_t columns,
                                Get const&  get) {
        std::vector<double> out(columns, std::nan(""));
        if(columns == 0 || window == 0) { return out; }
        auto const start = size > window ? size - window : 0;
        // the newest sample sits at the right edge; the window is laid out over all columns
        auto const offset = window - (size - start);
        for(std::size_t c = 0; c < columns; ++c) {
            auto const  from = c * window / columns;
            auto const  to   = std::max(from + 1, (c + 1) * window / columns);
            double      sum  = 0;
            std::size_t n    = 0;
            for(auto i = from; i < to; ++i) {
                if(i < offset) { continue; }
                auto const v = get(start + i - offset);
                if(std::isnan(v)) { continue; }
                sum += v;
                ++n;
            }
            if(n != 0) { out[c] = sum / static_cast<double>(n); }
        }
        return out;
    }
}   // namespace Detail

/// A tick step for `span` over about `ticks` labels: 1, 2, 2.5 or 5 times a power of ten.
inline double niceStep(double      span,
                       std::size_t ticks) {
    auto const rough = span / static_cast<double>(std::max<std::size_t>(ticks, 1));
    auto const power = std::pow(10.0, std::floor(std::log10(std::max(rough, 1e-9))));
    for(auto const m : {1.0, 2.0, 2.5, 5.0, 10.0}) {
        if(m * power >= rough) { return m * power; }
    }
    return 10.0 * power;
}

/// A curve: its style and its value at a history index (NaN: none there).
struct Curve {
    std::string                        style;
    std::function<double(std::size_t)> value;
};

/// A chart's vertical range: a fixed end, or the data's snapped to round ticks (so it moves in steps, not with every
/// sample).
struct Range {
    std::optional<double> low;
    std::optional<double> high;
    double                least{20};      ///< at least this much between the ends
    double                without{400};   ///< the high end without data
};

/// `curves` over the last `window` of `size` samples, `width` cells wide (axis included) and `height` rows; the first
/// curve is drawn over the later ones, but one of another style than "set" shares its cells. The ticks are labelled on
/// the rows they fall on.
inline Chart lineChart(std::size_t               size,
                       std::size_t               window,
                       std::size_t               width,
                       std::size_t               height,
                       std::vector<Curve> const& curves,
                       Range const&              range) {
    Chart chart;
    if(width <= axisWidth + 1 || height == 0) { return chart; }
    auto const cells   = width - axisWidth;
    auto const columns = cells * 2;

    std::vector<std::vector<double>> values;
    values.reserve(curves.size());
    double lo = std::numeric_limits<double>::infinity();
    double hi = -std::numeric_limits<double>::infinity();
    for(auto const& c : curves) {
        values.push_back(Detail::buckets(size, window, columns, c.value));
        for(auto const v : values.back()) {
            if(std::isnan(v)) { continue; }
            lo = std::min(lo, v);
            hi = std::max(hi, v);
        }
    }
    if(lo > hi) {
        lo = 0;
        hi = range.without;
    }
    lo = range.low.value_or(lo);
    hi = range.high.value_or(hi);
    if(hi - lo < range.least) {
        if(range.low) {
            hi = lo + range.least;
        } else {
            auto const mid = (lo + hi) / 2;
            lo             = mid - range.least / 2;
            hi             = mid + range.least / 2;
        }
    }
    auto const step = niceStep(hi - lo, std::max<std::size_t>(height / 3, 2));
    lo              = std::floor(lo / step) * step;
    hi              = std::ceil(hi / step) * step;
    if(hi <= lo) { hi = lo + step; }
    chart.low  = lo;
    chart.high = hi;

    auto const dots = height * 4;
    // a value's dot row, 0 at the top
    auto const rowOf = [&](double v) {
        auto const r
          = static_cast<long>(std::lround((hi - v) / (hi - lo) * static_cast<double>(dots - 1)));
        return static_cast<std::size_t>(std::clamp<long>(r, 0, static_cast<long>(dots) - 1));
    };

    std::vector<std::vector<std::uint8_t>> bits(curves.size(),
                                                std::vector<std::uint8_t>(cells * height, 0));
    for(std::size_t k = 0; k < curves.size(); ++k) {
        std::optional<std::size_t> previous;
        for(std::size_t c = 0; c < columns; ++c) {
            if(std::isnan(values[k][c])) {
                previous.reset();
                continue;
            }
            auto const r = rowOf(values[k][c]);
            // a steep step joined up, so the line stays a line
            auto const from = previous ? std::min(*previous, r) : r;
            auto const to   = previous ? std::max(*previous, r) : r;
            for(auto y = from; y <= to; ++y) {
                bits[k][(y / 4) * cells + c / 2] |= Detail::brailleBit(c % 2, y % 4);
            }
            previous = r;
        }
    }

    // each tick on the row its dot falls in; one label a row
    std::vector<std::optional<double>> labels(height);
    auto const ticks = static_cast<std::size_t>(std::lround((hi - lo) / step));
    for(std::size_t k = 0; k <= ticks; ++k) {
        auto const t    = hi - static_cast<double>(k) * step;
        auto&      slot = labels[rowOf(t) / 4];
        if(!slot) { slot = t; }
    }
    for(std::size_t row = 0; row < height; ++row) {
        ChartRow line;
        if(auto const& tick = labels[row]; tick.has_value()) {
            char label[24];
            std::snprintf(label,
                          sizeof(label),
                          step < 1 ? "%4.1f ┤" : "%4.0f ┤",
                          tick.value_or(0.0));
            line.axis = label;
        } else {
            line.axis = "     │";
        }
        for(std::size_t cell = 0; cell < cells; ++cell) {
            auto const   at  = row * cells + cell;
            std::uint8_t all = 0;
            // the curves here, the setpoint only where it is alone
            std::vector<std::size_t> here;
            for(std::size_t k = 0; k < curves.size(); ++k) {
                if(bits[k][at] == 0) { continue; }
                all = static_cast<std::uint8_t>(all | bits[k][at]);
                if(here.empty() || curves[k].style != "set") { here.push_back(k); }
            }
            if(here.size() > 1 && curves[here.front()].style == "set") { here.erase(here.begin()); }
            std::string const style = here.empty() ? "" : curves[here[cell % here.size()]].style;
            auto const        glyph = all == 0 ? std::string{" "} : Detail::braille(all);
            if(line.runs.empty() || line.runs.back().style != style) {
                line.runs.push_back(Run{glyph, style});
            } else {
                line.runs.back().text += glyph;
            }
        }
        chart.rows.push_back(std::move(line));
    }
    return chart;
}

/// Whose temperature: the one tip's or both arms' in one graph, or one arm's alone.
enum class Arms : std::uint8_t { all, onlyA, onlyB };

/// The temperature over its setpoint, at least 20 °C high.
inline Chart temperatureChart(std::deque<Sample> const& history,
                              std::size_t               window,
                              std::size_t               width,
                              std::size_t               height,
                              Arms                      arms = Arms::all) {
    std::vector<Curve> curves;
    if(arms != Arms::onlyB) {
        curves.push_back({"tip", [&](std::size_t i) { return degrees(history[i].tip); }});
    }
    if(arms != Arms::onlyA) {
        curves.push_back({"arm-b", [&](std::size_t i) {
                              auto const& b = history[i].tipB;
                              return b ? degrees(*b) : std::nan("");
                          }});
    }
    curves.push_back({"set", [&](std::size_t i) { return degrees(history[i].setpoint); }});
    return lineChart(history.size(), window, width, height, curves, Range{});
}

/// The graphs below the temperature.
enum class Graph : std::uint8_t { power, current, duty, pid };

inline constexpr std::array graphs{Graph::power, Graph::current, Graph::duty, Graph::pid};

constexpr std::string_view name(Graph g) {
    switch(g) {
    case Graph::power:   return "power";
    case Graph::current: return "current";
    case Graph::duty:    return "duty";
    case Graph::pid:     return "PID out";
    }
    return "?";
}

/// The heat comes in blocks of whole half-cycles: over single samples (0.1 s) power, current and duty would jump. Each
/// point is the mean of this many up to it: 1 s.
inline constexpr std::size_t smoothed = 10;

/// `g` at history index `i`, arm 0 (the one tip) or 1; NaN: no such arm then, or no current because nothing heated.
/// Power in W, current in A (the heated half-cycles' peak), duty in % of all half-cycles, the PID's output 0..10.
inline double graphValue(std::deque<Sample> const& history,
                         std::size_t               i,
                         Graph                     g,
                         std::size_t               arm) {
    auto const& now = history[i];
    if(arm == 1 && !now.tipB) { return std::nan(""); }
    if(g == Graph::pid) {
        auto const q = arm == 1 ? now.pidB : now.pid;
        return q.numerical_value_in(Protocol::hundredths) / 100.0;
    }
    double watts  = 0;
    double amps   = 0;
    double heated = 0;
    double all    = 0;
    for(auto k = i + 1 >= smoothed ? i + 1 - smoothed : 0; k <= i; ++k) {
        auto const& s = history[k];
        auto const& c = s.current[arm];
        watts += heatPower(c, s.supply48, 1).numerical_value_in(Protocol::si::watt);
        amps += peakAmps(c) * c.halfCycles;
        heated += c.halfCycles;
        all += s.halfCycles;
    }
    switch(g) {
    case Graph::power:   return all <= 0 ? std::nan("") : watts / all;
    case Graph::current: return heated <= 0 ? std::nan("") : amps / heated;
    case Graph::duty:    return all <= 0 ? std::nan("") : 100.0 * heated / all;
    case Graph::pid:     break;
    }
    return std::nan("");
}

inline Chart graphChart(std::deque<Sample> const& history,
                        std::size_t               window,
                        std::size_t               width,
                        std::size_t               height,
                        Graph                     g) {
    Range const range
      = g == Graph::power   ? Range{.low = 0, .high = std::nullopt, .least = 20, .without = 20}
      : g == Graph::current ? Range{.low = 0, .high = std::nullopt, .least = 15, .without = 15}
      : g == Graph::duty    ? Range{.low = 0, .high = 100, .least = 100, .without = 100}
                            : Range{.low = 0, .high = 10, .least = 10, .without = 10};
    return lineChart(history.size(),
                     window,
                     width,
                     height,
                     {
                       {  "tip", [&](std::size_t i) { return graphValue(history, i, g, 0); }},
                       {"arm-b", [&](std::size_t i) { return graphValue(history, i, g, 1); }}
    },
                     range);
}

/// The newest value as the graph's head says it: "38 W", "12.2 A", "40 %", "4.67", "-" for none.
inline std::string graphText(std::deque<Sample> const& history,
                             Graph                     g,
                             std::size_t               arm) {
    auto const v = history.empty() ? std::nan("") : graphValue(history, history.size() - 1, g, arm);
    if(std::isnan(v)) { return "-"; }
    switch(g) {
    case Graph::power:   return std::format("{:.0f} W", v);
    case Graph::current: return std::format("{:.1f} A", v);
    case Graph::duty:    return std::format("{:.0f} %", v);
    case Graph::pid:     return std::format("{:.2f}", v);
    }
    return "-";
}

/// How the rows of the graph card are shared: the temperature graph(s), then as many of the others as fit, each with a
/// head line of its own.
struct Layout {
    std::size_t temperatureRows{};   ///< of each temperature graph, without its head
    std::size_t others{};            ///< how many of the other graphs
};

inline constexpr std::size_t otherRows = 4;

constexpr Layout layout(std::size_t rows,
                        std::size_t temperatures,
                        std::size_t wanted) {
    constexpr std::size_t least = 5;   // of a temperature graph, its head included
    Layout                l{.temperatureRows = 0, .others = wanted};
    while(l.others != 0 && rows < temperatures * least + l.others * (otherRows + 1)) { --l.others; }
    auto const left   = rows - std::min(rows, l.others * (otherRows + 1));
    l.temperatureRows = std::max(left / temperatures, least) - 1;
    return l;
}

/// `text` (digits, '.', '-', ' ') in a three-row block font: three lines joined by '\n'.
inline std::string bigText(std::string_view text) {
    struct Glyph {
        char                       c;
        std::array<char const*, 3> rows;
    };

    static constexpr std::array<Glyph, 13> font{
      {
       {'0', {"█▀█", "█ █", "▀▀▀"}},
       {'1', {" ▀█", "  █", "  ▀"}},
       {'2', {"▀▀█", "█▀▀", "▀▀▀"}},
       {'3', {"▀▀█", " ▀█", "▀▀▀"}},
       {'4', {"█ █", "▀▀█", "  ▀"}},
       {'5', {"█▀▀", "▀▀█", "▀▀▀"}},
       {'6', {"█▀▀", "█▀█", "▀▀▀"}},
       {'7', {"▀▀█", "  █", "  ▀"}},
       {'8', {"█▀█", "█▀█", "▀▀▀"}},
       {'9', {"█▀█", "▀▀█", "▀▀▀"}},
       {'.', {" ", " ", "▀"}},
       {'-', {"   ", "▀▀▀", "   "}},
       {' ', {"   ", "   ", "   "}},
       }
    };
    std::array<std::string, 3> rows;
    for(auto const c : text) {
        auto const* glyph = &font.back();
        for(auto const& g : font) {
            if(g.c == c) { glyph = &g; }
        }
        for(std::size_t r = 0; r < 3; ++r) {
            if(!rows[r].empty()) { rows[r] += ' '; }
            rows[r] += glyph->rows[r];
        }
    }
    return rows[0] + "\n" + rows[1] + "\n" + rows[2];
}

}   // namespace Tui
