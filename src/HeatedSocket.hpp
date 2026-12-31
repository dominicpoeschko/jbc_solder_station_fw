#pragma once
// Whether something is in the heated connector, for the remote: from the tip guard's Er10 (an input that jumps between two mains
// polarities has nothing on it), asked at the Telemetry's rate. Er10 needs a few readings to say so (tweezers: about 0.6 s), so
// "a tool" is said only after a second of steady readings - not after Er10's hold of 3 s, which is about heating. The other
// connectors: SecondTool.hpp.
#include "remote/Outputs.hpp"

#include <cstdint>

struct HeatedSocket {
    static constexpr std::uint8_t sure
      = 10;   // updates with a steady reading in a row, 100 ms each

    constexpr void update(bool open) {
        if(open) {
            state_ = Protocol::Socket::empty;
            run_   = 0;
            return;
        }
        if(run_ < sure) { ++run_; }
        if(run_ == sure) { state_ = Protocol::Socket::tool; }
    }

    /// Another connector is heated from now on.
    constexpr void forget() { *this = HeatedSocket{}; }

    [[nodiscard]] constexpr Protocol::Socket state() const { return state_; }

private:
    Protocol::Socket state_{Protocol::Socket::unknown};
    std::uint8_t     run_{};
};
