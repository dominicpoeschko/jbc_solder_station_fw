//
// Created by patrick on 1/28/22.
//

#pragma once

#include "ApplicationConfig.hpp"
//

#include "TimingConfig.hpp"
//#include "LedgedHysteresis.hpp"
#include "displayManager.hpp"
#include "kvasir/Devices/Max31820.hpp"

#include <kvasir/Devices/Debounce.hpp>
#include <kvasir/Devices/I2C/Bus.hpp>
#include <kvasir/Devices/I2C/Device.hpp>
#include <kvasir/Devices/I2C/chips/Ktd2026.hpp>
#include <string_view>

template<typename Clock>
struct Application {
    using time_point_t = typename Clock::time_point;

    Kvasir::Max31820<TempOneWire, Clock> tempSensTransformer;
    using Rgb    = Kvasir::I2C::Chips::Ktd2026<>;
    using RgbDev = Kvasir::I2C::Device<I2C, Clock, Rgb>;
    using Digits = typename DisplayManager<I2C, Clock>::Device;
    /// Both parts of the board on one Bus: one device set, one engine (kvasir_devices SetOps.hpp).
    Kvasir::I2C::Bus<I2C, Clock, Digits, RgbDev> parts{};
    DisplayManager<I2C, Clock>                   display{parts.template get<Digits>()};
    RgbDev&                                      ledDriver = parts.template get<RgbDev>();
    Temp_t                                       heaterManager;

    Protocol::DegC solderTemp_;
    Protocol::DegC sleepTemp_{Protocol::degC(210)};
    RotaryEncoder::type
      preSetTemp_;   ///< the knob's count: whole degrees (knob() is it as a temperature)
    RotaryEncoder::type oldPreSetTemp_;

    std::uint32_t actionCounter_{1};
    std::uint32_t menuTimeOutCounter_{1};

    /// Remote-tunable (remote/Tunables.hpp), RAM only: TimingConfig.hpp's values after every boot.
    typename Clock::duration standbyTimeOut_{timingConfig::standbyTimeOut};
    typename Clock::duration sleepTimeOut_{timingConfig::sleepTimeOut};

    /// The status LED as last set (the remote shows it).
    Rgb::Colour::Value led_{};
    bool               ledSet_{false};

    time_point_t next{Clock::now()};
    time_point_t menuTime{Clock::now() + timingConfig::menuTimeOut};
    time_point_t failTime{Clock::now() + timingConfig::failTimeOut};

    /// A setpoint as the heater's (0.01 °C, Temp_t::Centi).
    static Temp_t::Centi celsius(Protocol::DegC c) {
        return TipReading::degrees(c.numerical_value_in(Protocol::si::degree_Celsius));
    }

    /// The knob's count (whole degrees) as a temperature, and back.
    static Protocol::DegC knob(RotaryEncoder::type v) {
        return Protocol::degC(static_cast<std::uint16_t>(v));
    }

    static RotaryEncoder::type knobCount(Protocol::DegC c) {
        return RotaryEncoder::type{c.numerical_value_in(Protocol::si::degree_Celsius)};
    }

    struct Init {};

    struct Sleep {
        explicit Sleep(time_point_t tSleep,
                       time_point_t tStandby)
          : timeOutSleep{tSleep}
          , timeOutStandby{tStandby} {}

        time_point_t timeOutSleep{};
        time_point_t timeOutStandby{};
    };

    struct Solder {
        explicit Solder(time_point_t t) : timeOutStandby{t} {}

        time_point_t timeOutStandby{};
    };

    struct Remove {};

    struct Standby {};

    struct Shutdown {};

    using StateMachine = std::variant<Init, Sleep, Solder, Remove, Standby, Shutdown>;
    StateMachine st_{Init{}};

    Application() {
        solderTemp_ = Remote::sanitized(TempEeeprom::value().values).solder;
        heaterManager.setTemp(celsius(solderTemp_));
        AdcIsr::temp    = &heaterManager;
        ZCD::onCrossing = &zcdCrossing;
        RotaryEncoder::cnt.store(knobCount(solderTemp_), std::memory_order_relaxed);
    }

    /// Called every loop turn with the state's colour: handed to the driver only when it changes (the device
    /// compares and queues each set; it re-sends what it holds when the part comes back).
    void setLed(Rgb::Colour::Value const& c) {
        if(ledSet_ && c == led_) { return; }
        ledSet_ = true;
        led_    = c;
        ledDriver.template set<Rgb::Colour>(c);
    }

    /// The solder temperature as a knob press takes it: the knob and the display move to it, the EEPROM stores it.
    void setSolderTemp(Protocol::DegC c) {
        solderTemp_ = c;
        preSetTemp_ = knobCount(c);
        RotaryEncoder::cnt.store(preSetTemp_, std::memory_order_relaxed);
        TempEeeprom::value().values.solder = solderTemp_;
        TempEeeprom::writeValue();
    }

    void setSleepTemp(Protocol::DegC c) { sleepTemp_ = c; }

    /// New timeouts count from the next state change.
    void setTimeouts(typename Clock::duration standby,
                     typename Clock::duration sleepDelay) {
        standbyTimeOut_ = standby;
        sleepTimeOut_   = sleepDelay;
    }

    /// Application::stateMachine's index: Protocol::State.
    [[nodiscard]] std::size_t state() const { return st_.index(); }

    bool tip1oldSleep{false};
    bool tip1oldRemoved{false};
    /// The tip guard's fault as last logged.
    TipFault tipFault_{TipFault::none};

    template<class... Ts>
    struct Overloaded : Ts... {
        using Ts::operator()...;
    };
    template<class... Ts>
    Overloaded(Ts...) -> Overloaded<Ts...>;

    template<typename Variant,
             typename... Matchers>
    auto match(Variant&& variant,
               Matchers&&... matchers) {
        return std::visit(Overloaded{std::forward<Matchers>(matchers)...},
                          std::forward<Variant>(variant));
    }

    void turn() {
        auto const currentTime{Clock::now()};
        //TODO
        bool         tip1Sleep{heaterManager.tip1Sleep};
        bool         tip1Removed{heaterManager.tip1Remove};
        std::uint8_t handlingEvent{0};
        if(tip1Sleep != tip1oldSleep) { ++handlingEvent; }
        if(tip1Removed != tip1oldRemoved) { ++handlingEvent; }
        tip1oldRemoved = tip1Removed;
        tip1oldSleep   = tip1Sleep;

        preSetTemp_ = RotaryEncoder::cnt.load(std::memory_order_relaxed);
        //display.setText("1223", std::nullopt);
        Button::handler([&](auto e, [[maybe_unused]] auto const& t) {
            switch(e) {
            case Button::Event::Type::releaseShort:
                {
                    //        modeChange           = true;
                    //        rotaryMode           = false;
                    solderTemp_                        = knob(preSetTemp_);
                    TempEeeprom::value().values.solder = solderTemp_;
                    TempEeeprom::writeValue();

                    //display.setStaticMode();
                    ++handlingEvent;
                }
                break;
            //TODO change button type
            case Button::Event::Type::hit:
            case Button::Event::Type::longPress:
            case Button::Event::Type::releaseLong: break;
            }
        });

        if(currentTime > next) {
            //KL_D("remove: {} sleep: {}", tip1Removed.getValue(), tip1Sleep.getValue());
            //KL_D("{}", st_.index());
            next += 10ms;
        }

        if(currentTime > failTime) { st_ = Shutdown{}; }
        // the tip guard (TipGuard.hpp; the ADC interrupt has switched the heater off already): a latched fault ends
        // in Shutdown like the 1 h limit - a retry would heat on the same broken reading again; Er4/Er7 only hold the
        // heater while their cause is there, the state machine runs on
        if(auto const why = heaterManager.guard.fault(); why != tipFault_) {
            logTipFault(why, tipFault_);
            if(why == TipFault::stuckOn) {
                // which polarity conducts: one only = one MOSFET of the switch shorted, its sign names which
                // (plans/jbc_stuck_switch)
                using namespace sc::literals;
                auto const s = heaterManager.guard.stuckSwitch();
                UC_LOG_C(
                  "Er9 on {} in a {} half-cycle; unheated half-cycles with current in a row: + {}, "
                  "- {}",
                  uc_log::metric<"stuckCurrent"_sc, "heater"_sc>(s.current),
                  std::string_view{s.positive ? "positive" : "negative"},
                  s.runPositive,
                  s.runNegative);
            }
            tipFault_ = why;
        }
        if(latches(tipFault_) && !std::holds_alternative<Shutdown>(st_)) { st_ = Shutdown{}; }
        watchTransformer();

        st_ = match(
          st_,
          [&]([[maybe_unused]] Init const& state) -> StateMachine {
              //Do init steps
              return Sleep{currentTime + sleepTimeOut_, currentTime + standbyTimeOut_};
          },
          [&](Sleep const& state) -> StateMachine {
              if(currentTime > state.timeOutSleep) {
                  setLed({0, 0, 3});
                  heaterManager.setTemp(celsius(sleepTemp_));
              } else {
                  setLed({0, 3, 0});
              }

              if(currentTime > state.timeOutStandby) { return Standby{}; }
              if(tip1Sleep) { return state; }
              return Solder{currentTime + standbyTimeOut_};
          },
          [&](Solder const& state) -> StateMachine {
              setLed({0, 0, 0});
              heaterManager.setTemp(celsius(solderTemp_));
              if(tip1Sleep) {
                  return Sleep{currentTime + sleepTimeOut_, currentTime + standbyTimeOut_};
              }
              if(tip1Removed) { return Remove{}; }
              if(currentTime > state.timeOutStandby) { return Standby{}; }
              return state;
          },
          [&](Remove const& state) -> StateMachine {
              heaterManager.setTemp(Temp_t::Centi{});
              setLed({1, 0, 2});
              if(tip1Removed) { return state; }
              return Sleep{currentTime + sleepTimeOut_, currentTime + standbyTimeOut_};
          },
          [&](Standby const& state) -> StateMachine {
              setLed({1, 1, 0});
              heaterManager.setTemp(Temp_t::Centi{});
              if(handlingEvent > 0) {
                  handlingEvent = 0;
                  return Sleep{currentTime + sleepTimeOut_, currentTime + standbyTimeOut_};
              }
              return state;
          },
          [&](Shutdown const& state) -> StateMachine {
              heaterManager.setTemp(Temp_t::Centi{});
              setLed({10, 0, 0});
              //To leave this state you must reboot the system
              return state;
          });

        if(heaterManager.heaterOn) {
            setLed({1, 0, 0});
        } else {
        }

        if(tipFault_ != TipFault::none) {
            display.setBlinkMode();   // "Er<n>", blinking while it holds
        } else if(knob(preSetTemp_) != solderTemp_) {
            ++actionCounter_;
            display.setBlinkMode();
        } else {
            display.setStaticMode();
        }
        display.displayValue = preSetTemp_;
        display.error        = static_cast<std::uint8_t>(tipFault_);

        tempSensTransformer.turn();
        display.turn();
        // the queued master's own turn, before the parts' (kvasir_devices I2C/Bus.hpp turn()): it starts what was queued
        // during a NAK's settle - the KTD2026's reset command is always NAKed (KTD2026 data sheet: "to be ignored"), and
        // until 2026-11-07 the next requests waited 2 s for the engine's timeout - plus the transfer timeout, the
        // stuck-SDA recovery and the dead-bus watch. This loop runs no Hook::MainLoop, where the master's Extends would
        // put it.
        ::I2C::turn();
        parts.turn();
        heaterManager.turn();
        TempOneWire::turn();
    }

    /// The transformer's limit (safetyConfig): the heater held off while it is hot, back by itself once it cooled.
    void watchTransformer() {
        auto const t = tempSensTransformer.temperature();
        if(!t) { return; }
        bool const held = heaterManager.inhibited.load(std::memory_order_relaxed);
        if(!held && *t > safetyConfig::transformerMax) {
            UC_LOG_W("transformer {}: heater held off", *t);
            heaterManager.inhibited.store(true, std::memory_order_relaxed);
        } else if(held && *t < safetyConfig::transformerResume) {
            UC_LOG_I("transformer {}: heater free again", *t);
            heaterManager.inhibited.store(false, std::memory_order_relaxed);
        }
    }

    /// One line per change: the display shows "Er" and the number.
    static void logTipFault(TipFault now,
                            TipFault before) {
        switch(now) {
        case TipFault::none:
            if(before == TipFault::overRange) {
                UC_LOG_I("Er4 cleared: tip reading plausible again, heater free");
            } else if(before == TipFault::noCurrent) {
                UC_LOG_I("Er7 cleared: heater current flows again, heater free");
            } else if(before == TipFault::jumping) {
                UC_LOG_I("Er10 cleared: tip reading steady again, heater free");
            }
            break;
        case TipFault::noRise:
            UC_LOG_C(
              "Er1 tip not heating: no rise at full power from cold - sensor or front end fault; "
              "heater off "
              "until a power cycle");
            break;
        case TipFault::slowRise:
            UC_LOG_C(
              "Er2 tip not heating: no rise for the heat delivered - sensor or front end fault; "
              "heater "
              "off until a power cycle");
            break;
        case TipFault::stuck:
            UC_LOG_C(
              "Er3 tip reading stuck while heating - ADC or front end fault; heater off until a "
              "power cycle");
            break;
        case TipFault::overRange:
            UC_LOG_W(
              "Er4 tip reading over range - open sensor or tip too hot; heater held until the "
              "reading is "
              "plausible for 3 s");
            break;
        case TipFault::fullPowerTooLong:
            UC_LOG_C(
              "Er5 setpoint not reached for the heat delivered - sensor or front end fault; heater "
              "off "
              "until a power cycle");
            break;
        case TipFault::tooLittleRise:
            UC_LOG_C(
              "Er6 tip reading rises too little for the heater current - front end gain fault; "
              "heater off "
              "until a power cycle");
            break;
        case TipFault::noCurrent:
            UC_LOG_W(
              "Er7 no heater current - tip out of the handle, heater open or switch dead; heater "
              "held, probed "
              "once a second");
            break;
        case TipFault::jumping:
            UC_LOG_W(
              "Er10 tip reading jumps between conversions - no thermocouple on the input (tip out "
              "of "
              "the handle, open contact); heater held until it is steady for 3 s");
            break;
        case TipFault::currentSense:
            UC_LOG_C(
              "Er8 heater current sensor zero implausible - current sense fault; heater off until "
              "a power "
              "cycle");
            break;
        case TipFault::stuckOn:
            UC_LOG_C(
              "Er9 heater current while switched off - a switch does not open; safe state (second "
              "switch "
              "open) until a power cycle");
            break;
        }
    }

    void fault() {
        //Display ERR
        setLed({10, 0, 0});
        display.turn();
        ::I2C::turn();
        parts.turn();
    }
};
