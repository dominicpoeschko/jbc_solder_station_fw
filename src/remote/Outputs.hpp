#pragma once
// The outputs a ForceOutputs (Protocol.hpp) can drive, as bits: shared by the protocol, the heater's Temp (which drives
// them) and the host. Nothing but the standard library in here.
#include <array>
#include <chrono>
#include <cstdint>

namespace Protocol {

/// The outputs ForceOutputs can drive (bits), by the board's names (~/repos/jbc_solder_station_hw).
enum Output : std::uint16_t {
    tipComSw = 1U << 0,   ///< PA10, COMMON_SW (Q9/Q10, U23): the switch the firmware heats with
    tip1Sw   = 1U
      << 1,   ///< PA9, TIP1_SW (Q13/Q14): tip 1's port - closed all the time while channel 1 is selected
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
/// The connectors a cartridge can sit in: 1 = J11, 2 = J10, 3 = J9 (its first tip, pin 2). One at a time: they share
/// the shell and COM wires, a second tool plugged in is heated too.
inline constexpr std::uint8_t channels = 3;
/// What the channel tunable can select: the connectors with a one-tip tool, and tweezers in J9 (Tweezers.hpp). J9 is always
/// selected as tweezers first, which heats nothing until the readings say what is plugged in (J9Tool.hpp); one tip goes on as 3.
inline constexpr std::uint8_t tweezers   = 4;
inline constexpr std::uint8_t selections = 4;

/// The connector a selection is plugged in.
constexpr std::uint8_t connector(std::uint8_t selection) {
    return selection == tweezers ? std::uint8_t{3} : selection;
}

/// What a connector holds, as far as the station can tell: its thermocouple input reads a temperature, or open.
enum class Socket : std::uint8_t { unknown, empty, tool };

/// The heated connector is empty and one other has a tool: that one, to be selected. Two others: a person's choice.
constexpr std::uint8_t onlyOther(std::array<Socket,
                                            channels> const& sockets,
                                 std::uint8_t                own) {
    if(sockets[own - 1U] != Socket::empty) { return own; }
    std::uint8_t found = own;
    for(std::uint8_t c = 1; c <= channels; ++c) {
        if(c == own || sockets[c - 1U] != Socket::tool) { continue; }
        if(found != own) { return own; }
        found = c;
    }
    return found;
}

/// The heater switches of the tips: one connector's closed at a time.
inline constexpr std::uint16_t tipSwitches = tip1Sw | tip2Sw | tip3Sw1 | tip3Sw2;
/// The thermocouple selects.
inline constexpr std::uint16_t tcSwitches = tip1TcSw | tip2TcSw | tip3TcSw1 | tip3TcSw2;

/// Channel `channel`'s heater switch; at channel 3 both, for one tool with one tip (J9's pin 4 has nothing on it then):
/// the SleepSw pulse lifts the shell, the thermocouple's other wire, and with both closed the second reading after it is
/// right, with tip3Sw1 alone only the tenth (measured 2026-12-29 with a C245, 250 to 170 °C) - longer than a HeatFrame.
/// Tweezers: arm A's alone, both would heat both arms; arm B's is armBSwitch.
constexpr std::uint16_t tipSwitch(std::uint8_t channel) {
    return channel == 3        ? static_cast<std::uint16_t>(tip3Sw1 | tip3Sw2)
         : channel == tweezers ? std::uint16_t{tip3Sw1}
         : channel == 2        ? std::uint16_t{tip2Sw}
                               : std::uint16_t{tip1Sw};
}

/// The switches closed in a half-cycle that senses the holder (`holder`) or not. Channel 3's second one is open then: closed it puts
/// the winding on J9's pin 4 and the sleep contact reads "in the stand" in the hand too - always with both closed, every other time
/// with it alone, never without it (measured 2026-12-29 with a C470; in the stand and at the changer all of them read right).
/// Closed again from the next crossing on, two before the first reading that counts.
constexpr std::uint16_t tipSwitchNow(std::uint8_t channel,
                                     bool         holder) {
    return holder && channel == 3 ? std::uint16_t{tip3Sw1} : tipSwitch(channel);
}

/// Channel `channel`'s thermocouple on the amplifier. U15 (ADG734, table II: 1 = side A) is a chain, TC+ first: tip 1 on
/// S4A or on to switch 3; there tip 2 on S3**B** (pin 14) or, with a 1, on to tip 3 - so tip 2's select is LOW for tip 2
/// and HIGH for tip 3 (measured 2026-12-29 with a warm C245 in J10 and J9).
constexpr std::uint16_t tcSelect(std::uint8_t channel) {
    return connector(channel) == 3 ? static_cast<std::uint16_t>(tip2TcSw | tip3TcSw1)
         : channel == 2            ? std::uint16_t{0}
                                   : std::uint16_t{tip1TcSw};
}

/// Tweezers' arm B, on J9's pin 4: its heater switch and its thermocouple on the amplifier.
inline constexpr std::uint16_t armBSwitch = tip3Sw2;
inline constexpr std::uint16_t armBSelect = tip2TcSw | tip3TcSw2;

/// What the station drives them to when nothing is forced and it does not heat: the channel selected - its switch closed
/// and its thermocouple on the amplifier (channel 1 from the start: HW::PinConfig), everything else open.
constexpr std::uint16_t idleOutputs(std::uint8_t channel) {
    return static_cast<std::uint16_t>(tipSwitch(channel) | tcSelect(channel));
}

}   // namespace Protocol
