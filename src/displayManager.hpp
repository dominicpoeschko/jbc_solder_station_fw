//
// Created by patrick on 1/25/22.
//
#pragma once

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <kvasir/Devices/I2C/Adapters/SegmentBackends.hpp>
#include <kvasir/Devices/I2C/Device.hpp>
#include <kvasir/Devices/I2C/chips/Pca9956b.hpp>

/// The three digits on the PCA9956B: the preset temperature, steady or blinking while it is
/// being changed. The glyphs, the wiring and the wire traffic are Kvasir::I2C::Pca9956bDisplay's.
template<typename I2C, typename Clock>
struct DisplayManager {
    /// 0x3F with a 2.2 k external resistor, as the board is built.
    using Leds   = Kvasir::I2C::Chips::Pca9956b<0x3F, Kvasir::Units::ohm(2200)>;
    using Device = Kvasir::I2C::Device<I2C, Clock, Leds>;

    std::uint32_t displayValue{};
    /// Not 0: "Er" and this digit instead of the value, "E" and two digits from 10 on (the tip guard's TipFault;
    /// Application blinks it).
    std::uint8_t error{};

    /// The device lives on the application's Bus with the other part of the board (one engine
    /// for both); this only drives the digits on it.
    Device&                              display;
    Kvasir::I2C::Pca9956bDisplay<Device> digits{display, Kvasir::Units::milliAmp(5)};

    explicit DisplayManager(Device& device) : display{device} {}

    DisplayManager(DisplayManager const&)            = delete;   // digits points at display
    DisplayManager& operator=(DisplayManager const&) = delete;

    void setBlinkMode() { digits.blink(Kvasir::SegmentDisplay::Blink::on); }

    void setStaticMode() { digits.blink(Kvasir::SegmentDisplay::Blink::off); }

    /// How often the digits go to the display: the frame and its LED bits are rebuilt and compared at every
    /// update(), and a 200/400 ms blink needs nothing finer (every loop turn cost ~13 % of the loop, profile
    /// 2026-11-06).
    static constexpr auto updatePeriod = std::chrono::milliseconds{10};

    void turn() {
        auto const now = Clock::now();
        if(now < nextUpdate_) { return; }
        nextUpdate_ = now + updatePeriod;
        // the digits only when what they show changed (setNumber divides by ten per digit)
        if(!filled_ || error != shownError_ || displayValue != shownValue_) {
            filled_     = true;
            shownError_ = error;
            shownValue_ = displayValue;
            fill();
        }
        digits.update(now);
    }

private:
    typename Clock::time_point nextUpdate_{};
    bool                       filled_{false};
    std::uint8_t               shownError_{};
    std::uint32_t              shownValue_{};

    void fill() {
        if(error != 0) {
            auto const code = std::min(error, std::uint8_t{99});
            auto const at   = [](unsigned d) {
                return Kvasir::SegmentDisplay::glyph(static_cast<char>('0' + d));
            };
            if(code < 10) {
                digits.setDigits({Kvasir::SegmentDisplay::glyph('E'),
                                  Kvasir::SegmentDisplay::glyph('r'),
                                  at(code)});
            } else {
                digits.setDigits(
                  {Kvasir::SegmentDisplay::glyph('E'), at(code / 10U), at(code % 10U)});
            }
        } else {
            digits.setNumber(static_cast<std::int32_t>(std::min(displayValue, std::uint32_t{999})));
        }
    }
};
