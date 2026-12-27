#pragma once

#include "HWConfig.hpp"
#include "chip/atsam_common/DMAC.hpp"
#include "chip/atsam_common/Sercom_I2CQueued.hpp"
#include "chip/atsam_common/Sercom_Usart.hpp"
////

#include "Temperature.hpp"
#include "ZeroCrossDetector.hpp"
#include "kvasir/Devices/OneWire.hpp"
#include "kvasir/Runtime/Standard.hpp"
#include "kvasir/Util/SaturatingValue.hpp"
#include "kvasir/Util/using_literals.hpp"
#include "remote/Tunables.hpp"

#include <chip/Evsys.hpp>
#include <chip/atsam_common/SamPushButton.hpp>
#include <chip/atsam_common/SamRotaryEncoder.hpp>
#include <compare>
#include <kvasir/StartUp/StartUp.hpp>
#include <ratio>
#include <type_traits>

using Clock = HW::SystickClock;
using Evsys = Kvasir::EVSYS::EvsysBase;
/// The queued SERCOM master: the same interface the RP2040 and RP2350 buses present, which
/// is what the kvasir_devices chip descriptions are written against.
using I2C = Kvasir::Sercom::I2C::I2CBehaviorQueued<HW::I2CConfig, Clock, 8, 16>;

// the default clean-up: the image's fatal start, HW::PinConfig::safeState (every heater and tip switch off)
// the fault handler, the stack protector, a boot-loop guard and the boot report (kvasir/Runtime/Standard.hpp)
using Runtime = Kvasir::Runtime::Standard<Clock>;

/// A panic (assert, abort, a smashed stack, a sanitizer report, a fault): the safe state ran first (the fatal start
/// below), the record for the next boot, then wait: HW::Watchdog (2 s, not fed any more) resets the board.
template<>
struct Kvasir::Panic::PanicReaction<Kvasir::Tag::User> {
    using type = Kvasir::Panic::OnPanic::Wait;
};

/// The transformer's MAX31820 bus: its slots not masked but checked against the 1-Wire limits, and placed between the
/// heater's mains-synchronous interrupts (the half-cycle timer's schedule). Masked, a slot held those interrupts off for
/// up to 70 us and the zero-cross interrupt ran 102 us late (notes/bench.md, 2026-11-07).
/// Its slots are timed on Clock::ShortInterval (the SysTick counter read once; the driver's default for this clock):
/// Clock::now() took ~4 us in the sanitize build, and four of them made every read slot 20 us of its 15 (2026-11-07).
struct TempOneWireConfig : Kvasir::OneWireDefaults {
    static constexpr auto slotTiming = Kvasir::OneWireSlotTiming::checked;

    struct SlotGate {
        static bool open(std::chrono::microseconds length) {
            return HalfCycleTimer<Evsys>::quietFor(length);
        }
    };
};

using TempOneWire = Kvasir::OneWire<Clock, HW::Pin::TrafoTemp, 16, TempOneWireConfig>;
static_assert(std::is_same_v<TempOneWire::SlotTimer,
                             Clock::ShortInterval>);

struct DmacConfig {
    static constexpr auto numberOfChannels = 1;
};

using Dma = Kvasir::DMAC::DmaBase<DmacConfig>;

/// The remote's UART (remote/Remote.hpp): receive interrupt into 64 bytes, transmit by DMA channel 0.
using RemoteUart = Kvasir::Sercom::Usart::UartBehavior<HW::DebugUartConfig,
                                                       Clock,
                                                       Dma,
                                                       Kvasir::DMAC::DMAChannel::ch0,
                                                       Kvasir::DMAC::DMAPriority::p0,
                                                       64>;

/// The NVIC priority of the EIC interrupt, which the zero crossings, the encoder and the button
/// share.
inline constexpr int eicPriorityValue = 2;

struct ButtonConfig {
    static constexpr auto longPressTime   = std::chrono::seconds{1};
    static constexpr auto useLong         = true;
    static constexpr auto useLongRelease  = true;
    static constexpr auto useShortRelease = true;
    static constexpr auto useTime         = true;
    static constexpr auto useHit          = true;
    static constexpr auto invert          = false;
    static constexpr auto eicPriority     = eicPriorityValue;
};

struct RotaryConfig {
    static constexpr auto useAcceleration = true;
    static constexpr auto eicPriority     = eicPriorityValue;
};

using Button        = Kvasir::SamPushButton<Clock, HW::Pin::RotarySw, 4, ButtonConfig>;
using RotaryEncoder = Kvasir::SamRotaryEncoder<Clock,
                                               HW::Pin::RotaryA,
                                               HW::Pin::RotaryB,
                                               Kvasir::SaturatingValue<std::uint16_t, 0, 512>,
                                               RotaryConfig>;

using ZCD = ZeroCrossDectecor<Clock, HW::Pin::ZeroCross, eicPriorityValue>;

using Eic = Kvasir::EIC::EicBase;

/// What the station keeps across a reset: every remote tunable (remote/Tunables.hpp), the solder
/// temperature among them. A knob press stores the solder temperature, the remote's StoreTunables all of
/// them. Nothing valid in the emulation (a new image, another layout): the defaults.
struct StoredSettings {
    bool           operator==(StoredSettings const&) const = default;
    Remote::Values values{Remote::defaults()};
};

using TempEeeprom = Kvasir::EepromEmulator<Clock, StoredSettings, 2, Kvasir::Nvm::Array::rwwee>;

/// The tip calibration (TipReading.hpp), in a record of its own: ResetTunables and StoreTunables ("F F") never touch
/// it, only the remote's SetCalibration writes it (remote/Remote.hpp). Nothing valid in it (a new image, never
/// calibrated, out of TipReading::valid()): calibrated 0 and the defaults, today's factor. No padding: the record's
/// CRC is over its bytes (chip_atsam_common NVMCTRL.hpp crc16).
struct StoredCalibration {
    bool                    operator==(StoredCalibration const&) const = default;
    std::uint16_t           calibrated{0};   ///< 1: set by a SetCalibration
    TipReading::Calibration calibration{TipReading::defaultCalibration};
};

static_assert(std::has_unique_object_representations_v<StoredCalibration>,
              "no padding bytes under the record's CRC");

/// Its own ring of two rows in the RWWEE array (D21G17L: 4 KB = 16 rows of 256 B; TempEeeprom has two more).
using CalEeprom = Kvasir::EepromEmulator<Clock, StoredCalibration, 2, Kvasir::Nvm::Array::rwwee>;

/// The heater's PID in integers (Kvasir::Control::Pid's integral form; a float one cost ~80 us of the tip interrupt,
/// notes/bench.md): setpoint and reading in 0.01 °C (TipReading::Centi), the output in 0.01 half-cycles (0..1000 of a
/// window's 10), the gains in thousandths, tau and dt in milliseconds.
using HeaterGainUnit = std::milli;
using HeaterTimeUnit = std::chrono::milliseconds;
using HeaterPid      = Kvasir::Control::Pid<std::int32_t, HeaterGainUnit, HeaterTimeUnit>;

// Every half-cycle (Temp::adcCallback, since 2026-11-07; plans/jbc_measurement_control/control.md, C3): kp 0.8
// (8 % of full power per °C), ki 1.0 per °C and second, kd 0.1 s on the measurement (positive: it damps - it brakes the
// heat-up by the rise rate, ~kp x the heater-to-sensor lag, so a sensor behind the heater does not overshoot), tau
// 0.1 s; output 0..1000 per mille of full power. Simulated: 20 -> 350 °C in 2.6 s (6.4 s with the PD before it: kp
// 0.3, kd 0.2 s, tau 0.7 s at 10 Hz braked ~110 °C early), overshoot <= 2.9 °C over every plant variant, no droop.
// Conversion noise above ~1 °C RMS: tau 0.2 s.
inline constexpr HeaterPid::Gains heaterGains{.kp     = 800,
                                              .ki     = 1000,
                                              .kd     = 100,
                                              .tau    = 100,
                                              .outMin = 0,
                                              .outMax = 1000};

using Temp_t = Temp<Clock, HeaterPid, heaterGains, ZCD, Evsys>;

struct AdcIsr {
    using regs = Kvasir::Peripheral::ADC::Registers<>;
    static inline Temp_t* temp{nullptr};
    using InterruptIndex = decltype(Kvasir::Interrupt::adc);

    static constexpr auto initStepInterruptConfig
      = list(action(Kvasir::Nvic::Action::SetPriority<1>{}, InterruptIndex{}),
             action(Kvasir::Nvic::Action::clearPending, InterruptIndex{}));

    /// The interrupt's worst duration by what it handled (main.cpp's loop report reads and clears it): a tip
    /// conversion (with the PID update, every one since 2026-11-07), a current conversion, anything else.
    enum Kind : std::uint8_t { tipWithPid, current, other, kindCount };

    static inline std::array<Clock::duration, kindCount> worst{};

    // ISR
    static void onIsr() {
        auto const start = Clock::now();
        Kind       kind  = other;
        if(temp != nullptr) {
            if(temp->s == Temp_t::State::waitTemp) {
                kind = tipWithPid;   // every tip conversion runs the PID
            } else if(temp->s == Temp_t::State::waitCurrent) {
                kind = current;
            }
            temp->adcCallback();
        } else {
            apply(read(regs::RESULT::result));
        }
        worst[kind] = std::max(worst[kind], Clock::now() - start);
    }

    using Isr = Kvasir::Nvic::Isr<std::addressof(onIsr), std::remove_const_t<InterruptIndex>>;
};

/// ZCD::onCrossing: the heater's half-cycle timer is scheduled from the zero-cross interrupt.
inline void zcdCrossing(Clock::duration ended,
                        Clock::duration next) {
    if(AdcIsr::temp != nullptr) { AdcIsr::temp->onCrossing(ended, next); }
}

/// TC4, the heater's half-cycle timer (HalfCycleTimer.hpp): the ADC's priority, so neither interrupts the other.
struct HalfCycleIsr {
    using InterruptIndex = decltype(Kvasir::Interrupt::tc4);

    static constexpr auto initStepInterruptConfig
      = list(action(Kvasir::Nvic::Action::SetPriority<1>{}, InterruptIndex{}),
             action(Kvasir::Nvic::Action::clearPending, InterruptIndex{}));

    static void onIsr() {
        if(AdcIsr::temp != nullptr) {
            AdcIsr::temp->onTimer();
        } else {
            Temp_t::Timer::onIsr([] {},
                                 [] {});   // flags cleared: before the application, nothing to time
        }
    }

    using Isr = Kvasir::Nvic::Isr<std::addressof(onIsr), std::remove_const_t<InterruptIndex>>;
};

using Startup = Kvasir::Startup::Startup<HW::ClockSettings,
                                         HW::ComBackend,
                                         Runtime,
                                         Clock,
                                         I2C,
                                         // the EIC's clock and enable; ZCD, RotaryEncoder and
                                         // Button bring their own EXTINT lines. The app drives
                                         // Button::handler() itself.
                                         Eic,
                                         ZCD,
                                         RotaryEncoder,
                                         Button,
                                         Evsys,
                                         AdcIsr,
                                         HalfCycleIsr,
                                         Dma,
                                         RemoteUart,
                                         HW::PinConfig>;

// The image's safe state (every Hook::SafeState entry of the list) is what each fatal path does first.
template<>
struct Kvasir::Panic::FatalStartReaction<Kvasir::Tag::User> {
    using type = Kvasir::Startup::SafeStateOf<::Startup>;
};
