//
// Created by patrick on 1/25/22.
//
#pragma once

#include "remote/Front.hpp"

#include <chrono>
#include <cstdint>
#include <kvasir/Devices/I2C/Adapters/SegmentBackends.hpp>
#include <kvasir/Devices/I2C/Device.hpp>
#include <kvasir/Devices/I2C/chips/Pca9956b.hpp>

/// The three digits on the PCA9956B: Front::Shown's text with the connector's decimal point, steady or blinking. The glyphs, the
/// wiring and the wire traffic are Kvasir::I2C::Pca9956bDisplay's.
template<typename I2C, typename Clock>
struct DisplayManager {
    /// 0x3F with a 2.2 k external resistor, as the board is built.
    using Leds   = Kvasir::I2C::Chips::Pca9956b<0x3F, Kvasir::Units::ohm(2200)>;
    using Device = Kvasir::I2C::Device<I2C, Clock, Leds>;

    /// The device lives on the application's Bus with the other part of the board (one engine
    /// for both); this only drives the digits on it.
    Device&                              display;
    Kvasir::I2C::Pca9956bDisplay<Device> digits{display, Kvasir::Units::milliAmp(5)};

    explicit DisplayManager(Device& device) : display{device} {}

    DisplayManager(DisplayManager const&)            = delete;   // digits points at display
    DisplayManager& operator=(DisplayManager const&) = delete;

    void show(Front::Shown const& s) {
        using namespace Kvasir::SegmentDisplay;
        Digits<3> d{};
        for(std::size_t i = 0; i < d.size(); ++i) {
            bool const point = (s.points >> i & 1U) != 0;
            d[i]             = static_cast<Glyph>(glyph(s.text[i]) | (point ? Seg::dp : blank));
        }
        digits.setDigits(d);
        digits.blink(s.blink ? Blink::on : Blink::off);
    }

    /// How often the digits go to the display: the frame and its LED bits are rebuilt and compared at every
    /// update(), and a 200/400 ms blink needs nothing finer (every loop turn cost ~13 % of the loop, profile
    /// 2026-11-06).
    static constexpr auto updatePeriod = std::chrono::milliseconds{10};

    void turn() {
        auto const now = Clock::now();
        if(now < nextUpdate_) { return; }
        nextUpdate_ = now + updatePeriod;
        digits.update(now);
    }

private:
    typename Clock::time_point nextUpdate_{};
};
