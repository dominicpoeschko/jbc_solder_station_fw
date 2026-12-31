#pragma once
// The fixed order of heating, sensing the holder and reading the tip (dominic, 2026-12-29: "more deterministic"): frames of
// `length` half-cycles, the same at every duty and at every connector.
//
//   crossing into slot 0   the PID's reading, dt always one frame
//   slot 0, at its peak    the SleepSw pulse and the holder's sleep/remove contacts
//   slots 0 ..             the heat the PID asked for, in one block from the front
//   the last slot          never heated
//
// The tip guard and the display also take every other reading nothing spoiled (clear()): an open or jumping thermocouple is
// seen within half-cycles while little is heated, as fast as the PID sees it at full power.
//
// Two things spoil a reading, and both lie as far before it as the frame allows:
// - A heated half-cycle (measured 2026-12-29, one C245, notes/bench.md): the reading right after it is wrong by tens of
//   degrees, after one or two idle ones by -8 .. +2 °C by its polarity, from the third on by less than 3. The block at the
//   front leaves three idle ones up to 4 of 7 heated; above that the tip is far from the setpoint.
// - The SleepSw pulse lifts the shell wire, the thermocouple's other end (measured the same day at channel 3): with both
//   of its tip switches closed the second crossing after it reads right, with one of them only the tenth - too long
//   for this frame.
// `length` is odd: the readings take both mains polarities in turn (the mean of two cancels what follows them), and so
// does the idle last slot. It costs 1/7 of the full power.
#include <algorithm>
#include <cstdint>

struct HeatFrame {
    static constexpr std::uint32_t length = 7;
    static_assert(length % 2 == 1);
    static constexpr std::int32_t whole
      = 1000;   // one half-cycle of heat; the PID's full output (per mille)

    /// Idle half-cycles after a heated one, and crossings after the holder's pulse, until a reading is clear.
    static constexpr std::uint32_t settled = 3;

    std::uint32_t slot{
      1};   // the first crossing is slot 2: a few readings before the first heat, no pulse yet
    std::uint32_t sinceHeat{
      settled + 1};   // crossings since the last heated half-cycle began, up to settled + 1
    std::uint32_t sincePulse{settled};   // ... since the holder's pulse, up to `settled`
    std::int32_t  owed{whole
                       / 2};   // half a half-cycle to start with: the frames round, not truncate
    std::int8_t   balance{};   // heated positive minus negative half-cycles: -1, 0 or 1
    bool          looking{
      false};   // this frame looks at the other connectors (SecondTool.hpp): no heat, no pulse, one reading

    /// A zero crossing, first of all: the next slot begins.
    constexpr void crossing() {
        sincePulse = senseHolder() ? 1 : std::min(sincePulse + 1, settled);
        slot       = slot + 1 == length ? 0 : slot + 1;
        sinceHeat  = std::min(sinceHeat + 1, settled + 1);
    }

    /// The PID's reading?
    [[nodiscard]] constexpr bool reading() const { return slot == 0; }

    /// A reading the guard and the display may take: the PID's, and every one with neither heat nor the pulse before it.
    [[nodiscard]] constexpr bool clear() const {
        return reading() || (!looking && sinceHeat > settled && sincePulse >= settled);
    }

    /// Is the holder sensed at this half-cycle's peak?
    [[nodiscard]] constexpr bool senseHolder() const { return slot == 0 && !looking; }

    /// The PID's output for the frame that begins. What a frame could not deliver is owed on, a part of a half-cycle too;
    /// nothing asked: no heat, and what a hold refused earlier is not made up for.
    constexpr void begin(std::int32_t out) {
        constexpr auto frame = static_cast<std::int32_t>(length);
        owed = out <= 0 ? std::min(owed, whole - 1)
                        : std::min(owed + (std::min(out, whole) * frame), (whole * frame) - 1);
    }

    /// Heat this half-cycle (`positive`: its polarity)? Then the caller reports heated(). A half-cycle that would take
    /// the polarities further apart than one is left to the next: no DC in the transformer.
    [[nodiscard]] constexpr bool due(bool positive) const {
        auto const after = balance + (positive ? 1 : -1);
        return !looking && owed >= whole && slot != length - 1 && after >= -1 && after <= 1;
    }

    /// The half-cycle due() asked for has really been heated (not refused by the guard or the transformer limit).
    constexpr void heated(bool positive) {
        owed -= whole;
        sinceHeat = 0;
        balance   = static_cast<std::int8_t>(balance + (positive ? 1 : -1));
    }

    /// Nothing owed any more (a trip, a ForceOutputs); the balance stays: it is the transformer's. So does `looking`: who ends
    /// a look puts the amplifier back (Temp::endLook).
    constexpr void reset() { owed = whole / 2; }
};
