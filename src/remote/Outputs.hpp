#pragma once
// The outputs a ForceOutputs (Protocol.hpp) can drive, as bits: shared by the protocol, the heater's Temp (which drives
// them) and the host. Nothing but the standard library in here.
#include <chrono>
#include <cstdint>

namespace Protocol {

/// The outputs ForceOutputs can drive (bits), by the board's names (~/repos/jbc_solder_station_hw).
enum Output : std::uint16_t {
    tipComSw = 1U << 0,   ///< PA10, COMMON_SW (Q9/Q10, U23): the switch the firmware heats with
    tip1Sw   = 1U
      << 1,   ///< PA9, TIP1_SW (Q13/Q14): tip 1's port - closed all the time in normal operation
    tip2Sw    = 1U << 2,    ///< PA8, TIP2_SW (Q3/Q4)
    tip3Sw1   = 1U << 3,    ///< PA6, TIP3_SW1 (Q5/Q6)
    tip3Sw2   = 1U << 4,    ///< PA7, TIP3_SW2 (Q7/Q8)
    select48V = 1U << 5,    ///< PA11: 48V_SW on, the two 24 V switches off (U2 inverts it for them)
    sleepSw   = 1U << 6,    ///< PA5: TIP_SHELL to +5VL (U13, Q2) - the holder and remove sensing
    tip1TcSw  = 1U << 7,    ///< PB5: ADG734 (U15) TIP1_TC to the amplifier's TC+
    tip2TcSw  = 1U << 8,    ///< PB4
    tip3TcSw1 = 1U << 9,    ///< PB3
    tip3TcSw2 = 1U << 10,   ///< PA3
};

inline constexpr std::uint16_t allOutputs = (1U << 11U) - 1U;
/// The longest a ForceOutputs holds; a longer hold is clamped (Ack clamped).
inline constexpr std::chrono::duration<std::uint16_t, std::milli> maxForce{10'000};
/// What the station drives them to when nothing is forced and it does not heat: tip 1 selected - its switch and its
/// thermocouple switch closed (HW::PinConfig), everything else open.
inline constexpr std::uint16_t idleOutputs = tip1Sw | tip1TcSw;

}   // namespace Protocol
