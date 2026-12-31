#pragma once
// The buzzer (Q1 switches it to ground, the gate high for the pulse's length; TDK PS1240P02BT) on PA21 = TCC0/WO[7], peripheral
// function F (SAM D21 DS40001882L Table 7-2). The loudness is the pulse's width.
#include "HWConfig.hpp"
#include "remote/Front.hpp"
#include "remote/Units.hpp"

#include <mp-units/systems/si.h>

namespace Buzzer {

/// The pitch from now on, 0 or silent: none.
inline void sound(Front::Hertz       pitch,
                  Protocol::Loudness loudness) {
    if(pitch == Front::Hertz{} || loudness == Protocol::silent) {
        HW::BuzzerTone::off();
        return;
    }
    // the fundamental goes with sin(pi x duty): 5 % is 16 dB below 50 %
    using mp_units::delta;
    auto const duty = loudness == Protocol::loudest ? delta<mp_units::percent>(50U)
                                                    : delta<mp_units::percent>(5U);
    HW::BuzzerTone::on(
      delta<mp_units::si::hertz>(std::uint32_t{pitch.numerical_value_in(mp_units::si::hertz)}),
      duty);
}

}   // namespace Buzzer
