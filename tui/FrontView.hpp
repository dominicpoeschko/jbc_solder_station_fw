#pragma once
// The station's front as text (remote/Front.hpp): its digits with their points, the LED and the tune by name. No screen.
#include "remote/Front.hpp"

#include <cstddef>
#include <string>
#include <string_view>

namespace Tui {

constexpr std::string_view name(Front::Led l) {
    using enum Front::Led;
    switch(l) {
    case off:      return "off";
    case empty:    return "empty";
    case found:    return "found";
    case heating:  return "heating";
    case ready:    return "ready";
    case sleep:    return "sleep";
    case changing: return "changing";
    case warning:  return "warning";
    case hot:      return "still-hot";
    case failed:   return "failed";
    case ended:    return "ended";
    }
    return "?";
}

constexpr std::string_view name(Front::Sound s) {
    using enum Front::Sound;
    switch(s) {
    case none:        return "-";
    case found:       return "found";
    case ready:       return "ready";
    case standbySoon: return "standby-soon";
    case endSoon:     return "end-soon";
    case held:        return "held";
    case failed:      return "failed";
    case on:          return "on";
    }
    return "?";
}

/// "3.20": connector 1's point is lit behind the left digit.
inline std::string digits(Front::Shown const& s) {
    std::string text;
    for(std::size_t i = 0; i < s.text.size(); ++i) {
        text += s.text[i];
        if((s.points >> i & 1U) != 0) { text += '.'; }
    }
    return text;
}

}   // namespace Tui
