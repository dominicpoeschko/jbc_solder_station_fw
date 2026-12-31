#pragma once
// What goes between the station and a host (tui/, the jbc_tui remote): aglio-serialised variants
// in aglio::Packager frames (start word, length, header CRC, body CRC-16), on two transports at
// once - uc_log's "control" duplex channel over the probe (uc_log_printer serves it as
// <build>/rtt_log/<target>/duplex.0.sock) and SERCOM1's USART on the debug pins PA18/PA19,
// 115200 8N1. Shared by the firmware, the host and the tests: nothing but the standard library, mp-units,
// aglio, Tunables.hpp, TipReading.hpp (the tip calibration) and Cartridge.hpp (its types) in here. Every quantity carries its unit in its type (remote/Units.hpp; aglio sends their
// number, AGLIO_USE_MP_UNITS, set by every build of this file).
#include "../Cartridge.hpp"
#include "../TipReading.hpp"
#include "Front.hpp"
#include "Outputs.hpp"
#include "Tunables.hpp"
#include "Units.hpp"

#ifndef AGLIO_USE_MP_UNITS
    #error "remote/Protocol.hpp needs AGLIO_USE_MP_UNITS: its quantities go over the wire"
#endif

#include <aglio/packager.hpp>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <variant>

namespace Protocol {

// host -> station. Every command carries a sequence number the Ack names.

/// Tunables, a Status and a Diagnostics at once (all three also come unasked).
struct Get {
    std::uint16_t seq;
};

/// One tunable to `value` (the alternative names which: Remote::Index), clamped to its range; the solder temperature
/// is taken like a knob press (shown, stored in the EEPROM), the others are RAM only.
struct SetTunable {
    std::uint16_t   seq;
    Remote::Tunable value;
};

/// Every RAM-only tunable back to its default (the solder temperature stays); nothing stored changes.
struct ResetTunables {
    std::uint16_t seq;
};

/// Every tunable as it is now into the EEPROM emulation: what the station starts with after a reset.
struct StoreTunables {
    std::uint16_t seq;
};

/// The link counters and the loop's longest turn back to zero.
struct ClearCounters {
    std::uint16_t seq;
};

/// A diagnosis on the bench (dominic, 2026-11-06): the outputs in `mask` driven to `values` for `hold`, the
/// station's own control of them suspended - the heater loop does not switch while one is forced. Then released by
/// the station itself (its own states back); mask 0 releases at once. Refused while latched (the 1 h latch, Shutdown,
/// a latched tip fault); a latched tip guard trip or the transformer limit ends it. The ONLY command that can switch
/// the heater: tipComSw with tip1Sw closes tip 1's heater circuit.
struct ForceOutputs {
    std::uint16_t seq;
    std::uint16_t mask;
    std::uint16_t values;
    Millis16      hold;   ///< at most maxForce
};

/// The tip reading's calibration (TipReading::Calibration: reading = offset + count x perCount, the station's two-point
/// calibration - plans/jbc_measurement_control/run_sheet.md): used from the next tip conversion on and written to its
/// own EEPROM record at once, apart from the tunables - ResetTunables and StoreTunables ("F F") leave it alone.
/// TipReading::defaultCalibration is the uncalibrated reading. Ack outOfRange outside TipReading::valid() (nothing
/// changes), refused while latched.
struct SetCalibration {
    std::uint16_t           seq;
    TipReading::Calibration calibration;
};

using Command = std::variant<Get,
                             SetTunable,
                             ResetTunables,
                             ClearCounters,
                             StoreTunables,
                             ForceOutputs,
                             SetCalibration>;

// station -> host

/// The station's state machine (Application::stateMachine, same order).
enum class State : std::uint8_t { init, sleep, solder, remove, standby, shutdown };

/// Temp::State, the ADC's measurement cycle (same order).
enum class AdcState : std::uint8_t {
    init,
    waitTemp,
    waitCurrentStart,
    waitCurrent,
    waitHeaterTurnOff
};

/// The heater current at the peaks of the half-cycles that heated since the last Telemetry.
struct HeatCurrent {
    MilliAmps16  peak;         ///< their mean, without its sign (0: none heated)
    std::uint8_t halfCycles;   ///< how many
    bool         clipped;      ///< one was at the ADC's end (+13.2 A): more than it says
};

/// Tweezers' second arm; the rest of the Telemetry is arm A's then, heatedCycles both arms'.
struct ArmB {
    DeciDegC tip;   ///< its last reading
    HalfCycles100
      pid;   ///< per hundred of a tenth of its share of the frame (0..1000 = nothing..full)
    HeatCurrent current;
};

/// The heater loop since the last Telemetry, every Telemetry period: one ADC conversion of the tip
/// a mains half-cycle.
struct Telemetry {
    DeciDegC            tip;   ///< mean of the half-cycles' tip temperatures
    DeciDegC            tipMin;
    DeciDegC            tipMax;
    DeciDegC            setpoint;       ///< what the loop regulates to now (0 in standby/remove)
    std::uint16_t       rawTemp;        ///< the last tip ADC result
    std::uint16_t       rawCurrent;     ///< the last heater current ADC result
    HalfCycles100       pid;            ///< the PID's output, 0..10 half-cycles
    std::uint8_t        halfCycles;     ///< tip conversions in this period
    std::uint8_t        heatedCycles;   ///< of those, with the heater on
    HeatCurrent         current;        ///< the one tip's or arm A's
    std::optional<ArmB> armB;           ///< only while tweezers are selected
};

/// What the station knows about the tools plugged in: on every change, and once a second.
struct Tools {
    std::uint8_t                 selected;   ///< the tunable channel: 1..3, or tweezers
    std::array<Socket, channels> sockets;    ///< J11, J10, J9 (tweezers selected: arm A)
    std::array<DeciDegC, channels>
           readings;   ///< what an occupied one read last; the selected one: 0 (Telemetry)
    Socket armB;       ///< tweezers selected: arm B
    Cartridge::Type
      type;   ///< in the selected one: named by its current at the first heat, c120 by its readings
    bool        supply48;   ///< the windings are at 48 V, else 24 V
    MilliAmps16 namedBy;    ///< the peak current that named it, 0: not named
};

/// Status bits.
enum Flag : std::uint8_t {
    heaterOn    = 1U << 0,
    tipInSleep  = 1U << 1,   ///< tip 1 in its holder
    tipRemoved  = 1U << 2,   ///< tip 1 out of the handle
    latched     = 1U << 3,   ///< the 1 h safety latch: off until a power cycle
    presetDirty = 1U
      << 4,   ///< the knob shows a value not pressed yet (the digits blink; forgotten after 5 s)
    tipNotHeating = 1U
      << 5,   ///< the tip guard latched (Status::tipFault says why): heater off until a power cycle
    transformerHot = 1U
      << 6,   ///< the transformer is over its limit: heater held off until it cooled
    tipHeld = 1U
      << 7,   ///< the tip guard holds the heater (Er4, Er7, Er10, Er11; Status::tipFault): clears by itself
};

struct Status {
    State        state;
    AdcState     adc;
    std::uint8_t flags;     ///< Flag bits
    Front::Shown front;     ///< the LED and the digits as they are now
    Front::Sound sound;     ///< the tune played last
    DegC         preset;    ///< the knob's value
    Uptime       uptime;    ///< since boot: smaller than the last one = the station was reset
    Seconds32    latchIn;   ///< until the 1 h latch, 0 once latched
    std::uint8_t
      tipFault;   ///< what the tip guard holds the heater for (src/TipGuard.hpp TipFault, the display's "Er<n>"), 0: none
    std::uint16_t forced;    ///< Output bits a ForceOutputs drives now
    std::uint16_t outputs;   ///< Output bits whose pin is high now, read back from the pins
};

/// PM.RCAUSE of this boot (the station's chip: power-on, brown-out 1.2/3.3 V, reset pin, watchdog,
/// software).
enum class ResetCause : std::uint8_t { unknown, por, bod12, bod33, ext, wdt, syst };

/// One transport's counters since boot or ClearCounters.
struct LinkCounters {
    std::uint32_t framesIn;
    std::uint32_t framesOut;
    std::uint16_t badBytes;   ///< skipped while looking for a frame (garbage, CRC errors)
    std::uint16_t dropped;    ///< reports given up on: nobody reading
};

/// The heater current at the peak of the half-cycles the station did not heat, one mains polarity, over the last
/// second: a switch that does not open shows here - in one polarity only for one shorted MOSFET of its pair
/// (plans/jbc_stuck_switch). Signed as the sensor: positive from U18 IP+ to IP-, TIP_COM toward COMMON_SW.
struct OffCurrent {
    MilliAmps16  mean;
    MilliAmps16  extreme;      ///< the half-cycle furthest from 0, its sign kept
    std::uint8_t halfCycles;   ///< 0: none (the mean and extreme are 0)
};

/// What the tip guard's Er9 (a switch that does not open) tripped on.
struct StuckSwitch {
    MilliAmps16  current;       ///< the half-cycle that tripped it, signed as OffCurrent
    bool         positive;      ///< its mains polarity (the zero-cross detector's)
    std::uint8_t runPositive;   ///< each polarity's unheated half-cycles with current in a row then
    std::uint8_t runNegative;
    std::uint16_t
      outputs;   ///< Output bits high at the trip, before the safe state: which switch was the open one
    std::uint16_t forced;   ///< Output bits a ForceOutputs drove then
};

struct Diagnostics {
    /// The zero-cross detector's averages, both edges.
    std::array<Micros16, 2> mainsHalfPeriod;
    /// MAX31820 on the transformer, nothing without a reading.
    std::optional<DeciDegC> transformer;
    ResetCause              resetCause;
    bool                    fusesOk;          ///< the fuse bits were right (or written) at boot
    bool                    eepromPending;    ///< a store of the solder temperature still to go
    DegC                    eeprom;           ///< the solder temperature the EEPROM holds
    Micros32                maxTurn;          ///< the main loop's longest turn
    std::uint32_t           adcConversions;   ///< ADC interrupts since boot
    LinkCounters            probe;            ///< the RTT duplex channel
    LinkCounters            uart;             ///< SERCOM1
    /// [0] the positive, [1] the negative mains polarity
    std::array<OffCurrent, 2>  offCurrent;
    std::optional<StuckSwitch> stuck;   ///< nothing until Er9 tripped
};

/// The tunables in use, and what the EEPROM emulation holds - what a reset brings back (Remote::info<I>()
/// has names, units, ranges and defaults).
struct Tunables {
    Remote::Values values;
    Remote::Values stored;
};

/// The tip calibration the station converts with: at boot, on a Get and after a SetCalibration.
struct TipCalibration {
    TipReading::Calibration value;
    bool calibrated;   ///< from the calibration record; false: none, the defaults
    bool pending;   ///< the record's write did not reach the flash yet: retried from the main loop
};

/// The answer to a command.
struct Ack {
    /// storePending: the NVM controller refused the write; it is retried from the main loop
    /// (Diagnostics.eepromPending, TipCalibration.pending say when it is in). outOfRange: a value outside what the
    /// command takes, nothing changed (SetCalibration).
    enum class Code : std::uint8_t { ok, clamped, refused, badIndex, storePending, outOfRange };
    std::uint16_t seq;
    Code          code;
};

using Report = std::variant<Telemetry, Status, Diagnostics, Tunables, Ack, TipCalibration, Tools>;

// framing

/// CRC-16/CCITT-FALSE, as water_mix and psu302: in software on both sides so they cannot disagree. A byte at a time
/// from a 256-entry table (512 bytes of flash): bit by bit it was ~4 % of the station's loop (profile, 2026-11-06).
struct Crc {
    using type = std::uint16_t;

    /// The bit-by-bit definition, which the table is made of (and the tests hold it to).
    static constexpr type calcBitwise(std::span<std::byte const> data) {
        std::uint32_t crc = 0xFFFF;
        for(auto const byte : data) {
            crc ^= static_cast<std::uint32_t>(byte) << 8U;
            for(int bit = 0; bit < 8; ++bit) {
                crc = ((crc & 0x8000U) != 0 ? (crc << 1U) ^ 0x1021U : crc << 1U) & 0xFFFFU;
            }
        }
        return static_cast<type>(crc);
    }

    static constexpr std::array<type, 256> table = [] {
        std::array<type, 256> t{};
        for(std::uint32_t i = 0; i < 256; ++i) {
            std::uint32_t crc = i << 8U;
            for(int bit = 0; bit < 8; ++bit) {
                crc = ((crc & 0x8000U) != 0 ? (crc << 1U) ^ 0x1021U : crc << 1U) & 0xFFFFU;
            }
            t[i] = static_cast<type>(crc);
        }
        return t;
    }();

    static constexpr type calc(std::span<std::byte const> data) {
        std::uint32_t crc = 0xFFFF;
        for(auto const byte : data) {
            auto const index = ((crc >> 8U) ^ static_cast<std::uint32_t>(byte)) & 0xFFU;
            crc              = ((crc << 8U) ^ table[index]) & 0xFFFFU;
        }
        return static_cast<type>(crc);
    }
};

struct PackagerConfig {
    using Crc                                   = Protocol::Crc;
    using Size_t                                = std::uint8_t;
    static constexpr std::uint16_t packageStart = 0x1BC0;
    static constexpr Size_t        maxSize      = 96;
};

using Packager = aglio::Packager<PackagerConfig>;

/// The firmware's frame buffers.
inline constexpr std::size_t maxFrame = PackagerConfig::maxSize;

}   // namespace Protocol
