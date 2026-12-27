# Soldering station specifications

## Safety features
- turn off:
  - station is on longer than 1 hour
  - if transformer temperature is > 50°C. Transformer external temp max: 40°C
  - station is not handled for 5 minutes. Handling events:
    - turning knob
    - pressing knob
    - toggling sleep/remove signals
  - watchdog triggered
  - the tip reading or the heater current does not answer the heating (src/TipGuard.hpp; the display blinks the code)
    - until a power cycle:
      - Er1: no rise at full power from cold (+15 °C in 1 s)
      - Er2: the heat not answered: the heater's current says it runs away from the reading, or no rise for the heat delivered (a lying sensor in open air cut within ~9 s)
      - Er3: the reading stuck while heating
      - Er5: the setpoint not reached for the heat delivered
      - Er6: too little rise for the heater current (a front end with too little gain)
      - Er8: the current sensor's zero implausible at boot
      - Er9: heater current while it is switched off (a switch that does not open: both switches opened); checked only in unheated half-cycles, so at 100 % duty
        it waits until the controller backs off (accepted: at full power the heat is wanted anyway)
    - clearing by themselves (nothing heats meanwhile):
      - Er4: the reading over range (> 600 °C); clears 3 s after it is plausible again
      - Er7: no heater current (tip out of the handle, heater open); probed once a second, clears when it draws
      - E10 (Er10): the tip reading jumps by more than 100 °C between two conversions, 5 times in a row (no thermocouple on the input: a cartridge out of the handle reads 112/619 °C in turn); clears 3 s after it is steady
  - instant when remove signal
  - after 0...1-minute when sleep signal

## Settings
- Soldering temperature
- Sleep time
## Remote (`tui/`)
A terminal remote, `jbc_tui` (RTXUI): the tip against its setpoint as a graph, the heater's duty, the state, the 1 h
latch countdown, diagnostics (mains frequency, transformer temperature, reset cause, EEPROM, link counters) and the
tunables (solder and sleep temperature, PID gains, standby and sleep times). A change is used at once but kept in
RAM; `s` stores them all in flash, which the station starts with after a reset (the solder temperature is stored at
once, as with the knob). `●` marks a value that is not stored yet. A bad set in flash: `F F` (or the
"Defaults → flash" button) puts the defaults back and stores them (the solder temperature stays).
It speaks `src/remote/Protocol.hpp` (aglio frames) over two links at once:
- the J-Link: `just log debug` in one terminal, `just tui` in another (the RTT duplex channel "control");
- SERCOM1's UART on the debug pins, TX PA18 / RX PA19, 115200 8N1: `just tui /dev/ttyUSB0`.

Without a station: `just fake` and `just tui /tmp/jbc_fake.sock`. Tests: `just test`, `just tui-test`.
