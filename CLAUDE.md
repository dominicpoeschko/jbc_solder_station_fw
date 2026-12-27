# jbc_solder_station_fw: notes for Claude

Soldering station firmware (ATSAMD21, src/). Read kvasir_work/CLAUDE.md first; this file: what is true for this
firmware only. On no probe since 2026-11-15 (root board table; bench notes: "On the bench" below); runs owed before then:
plans/refactor_analysis/sam_board_runs.md.

## The safety latch (the stated exception to "every error recovers by itself")

- **One hour after boot the station turns the heater off and stays off until a person power-cycles it - on purpose**
  (written down 2026-10-21, refactor step 132; the behaviour predates the refactor). Two places, both 1 h
  (src/TimingConfig.hpp): the state machine's `Shutdown` (`failTimeOut`, src/Application.hpp: heater 0, LED red, "To
  leave this state you must reboot the system"), and `main()` after `maxRuntime`: leaves its loop, disables the ADC
  interrupt (it switches the heater on, `Temp::adcCallback`), runs the safe state (`HW::PinConfig::safeState`: every
  heater and tip switch off; the `Hook::SafeState` entry every fatal path runs too), logs `Failed...`, then only shows
  the error and feeds the watchdog. Reason: a reset (watchdog, reboot, retry) would heat again with nobody at the
  iron ("a reset would heat again", comment at that loop). README "Safety features": "station is on longer than 1
  hour -> turn off". kvasir_work/CLAUDE.md's rule wants such a latch stated: this is it. Do not "fix" it into a recovery.
- **Every build before 2cc02a7 (2026-10-30) can leave the heater ON for good at the 1 h exit** (found 2026-10-30 from a
  field report, "blows the fuse, stuck with the heater on"): its main ran `HW::Fault_CleanUpAction();` - a struct, so a
  temporary, no call - and left the ADC interrupt (switches the heater on) running while nothing polled
  `Temp::handler()` (the only switch-off), no watchdog. Heater on then, or turned on by the next conversion, stays on:
  odds about the duty, LED red. A station failing ~1 h after power-on runs such a build; 2cc02a7 disables the ADC
  interrupt and really runs the safe state. The friend's station fails FAST - not the whole story. Guards added
  that day for the other ways (constants: `safetyConfig` in src/TimingConfig.hpp, first guesses, no station run -
  sam_board_runs.md "jbc heater guards"): `safeState` clears `b10` too (`heat<true>()` drives it with `tipComSw`); the
  switch-off no longer depends on the main loop alone - the ADC interrupt switches off when the next crossing's
  conversion finds the heater on (`lateSwitchOffs`); a current conversion that never comes times out
  (`currentTimeOuts`); the README's transformer limit holds the heater off above 50 °C, back below 45 °C (recovers by
  itself; no MAX31820 reading holds nothing).
- **The second stated latch: the tip guard** (2026-10-30 "tip did not warm", widened 2026-11-01 into
  `src/TipGuard.hpp`, fed by `Temp::adcCallback`: tip conversion and PID, current at each peak).
  - LATCHED until a power cycle (a retry would heat on the same broken reading): `Er1` no rise from cold (+15 °C in 1 s
    at full power below 150 °C), `Er2` the heat not answered (dominic 2026-11-07: "judge rise, not time", "consider
    the current flow into the error - in open air at 100 % a tip glows in ~20 s"): the PTC heater's peak current
    falls 25 % beyond what the reading's rise explains (the heater runs away), or the 0.3 s mean does not rise 3 °C
    for its heat budget; `Er3` raw ADC stuck (span <= 2 over 500 ms with >= 1/4 heated), `Er5` setpoint not reached
    for the heat budget; budgets long (34 / 102 s of full power) only with the PTC seen and the current showing the
    heat leaving, else 35 A s (~7.4 s) - a lying sensor in open air cut in <= 9 s (15 / 30 s before); `Er6` too little
    rise for the heater current (from below 50 °C: >= 8.4 °C
    per peak-A s over 7.8 A s - a front end with too little gain), `Er8` current sensor zero outside 1.47..1.83 V,
    `Er9` current > 0.5 A in 3 unheated half-cycles in a row (a switch that does not open: the safe state opens
    Tip1Sw; at 100 % duty there is no unheated half-cycle, so it waits until the controller backs off - dominic
    2026-11-01: accepted, no forced off half-cycle).
  - HELD, clearing by themselves (dominic, 2026-11-01: a pulled tip must not latch): `Er4` over range (> 600 °C for 5
    conversions, not while removed; clears after 3 s at <= 550 °C without a break), `Er7` no current (< 0.5 A at the
    peak for 5 heated half-cycles; one probe half-cycle a second, clears when one draws), `Er10` jumping (2026-11-06,
    display `E10`: two conversions in a row > 100 °C apart, 5 times in a row, not while removed; judged per
    conversion - the two-sample mean hides it; clears after 3 s without a jump).
  - Nothing heats while any holds; windows restart (a broken sensor trips again at the next heat-up). Nothing heats
    before the current zero is measured (8 unheated half-cycles after boot). The ADC interrupt switches off at once
    (`Temp::tripOff`; `switchOff()` runs `HW::PinConfig::safeState` for a latched fault only - a held one keeps the
    tip selected for its recovery); a latched one ends in `Shutdown`; display blinks `Er<n>`; log one line per change;
    remote `Status.tipFault` + flag `tipNotHeating` (latched) or `tipHeld`. Numbers and sources: `safetyConfig` in
    src/TimingConfig.hpp (the 165 °C/s heat-up is a retailer's "350 °C in 2 s", unchecked); tests:
    `tests/tip_guard_test.cpp` (closed loop, simulated tip). Owed: a station run (sam_board_runs.md "jbc tip guard").
  - Before, a sensor reading low asked for full power for ever (until the 5 min standby). The ADC is in spec since
    2026-11-07 (1.5 MHz, 64 samples, 427 us a result: src/AdcTiming.hpp); 0.01115 °C/count was tuned at 6 MHz, so
    calibrate (`cal=`, plans/jbc_measurement_control/run_sheet.md).
- **Tip guard traps** (2026-11-01):
  - Feed it the power really APPLIED, not demanded: the 2026-10-30 rule saw "full" while the transformer limit held
    the heater off and would have latched a cooling transformer's station as "tip did not warm" (Er1: `out > 920 &&
    !inhibited`, Temp::fullPowerAbove; Er2/Er5 count only heated half-cycles' current).
  - Er2/Er5 (2026-11-07, plans/jbc_measurement_control/control.md "Er2 by the current"): a time window at "full
    power" broke on the 100 Hz PID's dips and latched a healthy plane; a heat budget alone left a lying sensor 25 s in
    open air. The current tells open air (heater hot: current falls) from a joint (heater cool: current holds) without
    the thermocouple: relative to the stretch's own reference (taken 0.4 s in - the heater's lead to full power would
    read as heating), the reading only as a rise (an allowance at alpha 0.006, capped for a falling reading), 25 %
    margin (the mains may drift 10 %; 15 % tripped setpoint steps with the sensor at the tip). The PTC is "seen" once
    a stretch's reading rose 140 °C with the current down 15 %; forgotten at a pulled tip. Known limits: alpha (unchecked)
    below ~0.0015/K misses half the gain, below ~0.0012/K never sees the PTC (every heavy joint trips at ~7 s);
    a joint drawing more than the heater gives trips like a sinking sensor; ki 0 droops into Er2. Run sheet C6 (R(T))
    owed before trusting it.
  - Er1 needs the PID's demand, not "10 of 10 heated": judged after the window, Er6 (1.0 s) beat it (1.1 s).
  - Er9's 3 unheated half-cycles in a row: the spread delivery (2026-11-07) interleaves heat - immediate up to ~25 %
    duty, above ~33 % only once a shorted switch's heat drives the PID down (test: 0.04 s); a heated one keeps resetting
    the run on purpose (current read right after heat must not add up).
  - **Er9 missed ONE shorted FET until 2026-11-07** (dominic: "tip always on as soon as I plug it in"): each switch is
    two BSC098N10NS5 source to source, so one shorted FET conducts half-wave through the other's body diode - every
    other unheated half-cycle had no current and reset the single run; no safe state, Tip1Sw stayed closed. Now a run
    per mains polarity too (50 ms; the any-polarity run keeps both-shorted at 30 ms); the Er9 line and the 1 Hz
    `heater::offMean*/offExtreme*` metrics give the polarity and sign, which name the FET (Q9/Q10 COMMON, Q13/Q14
    TIP1). A one-polarity fault already there at boot moves the current zero by half its current: Er8. Plan, netlist
    facts, steps: plans/jbc_stuck_switch/PLAN.md.
  - A sensor failing low in use: the first PID input after the drop is the two-sample mean (half the old reading), so
    a stretch anchored there got the 15 s rule - the guard re-anchors to the fast rule once the reading falls below
    150 °C.
  - The PD loop before 2026-11-07 had no integral: a test waiting for "at the setpoint" never ended for a big cartridge
    (~17 °C droop at 450 °C in tests/tip_guard_test.cpp's high-loss tip) - wait for "out of full power".
  - A reading-only check cannot catch a low-gain front end fast (x1/3: the simulated tip was at ~840 °C when the old
    Er5 fired at 30 s); Er6 (current) catches 1/3 of the gain in ~1.1 s, but no check on reading and current can tell a lower
    gain from a heavier cartridge: half the gain passes (simulated tip at ~660 °C for a 350 °C reading).
  - Mutants under the tests' `-Werror`: one that leaves a variable unused or a tautology does not build - keep the
    operand used. A self-clearing fault hides a false trip from an end-state check: assert "no fault at any time"
    (`Station::sawFault`; the over-range persistence mutant survived until then).
  - The boot current zero is the MEDIAN of 8 unheated samples (2026-11-01): one 5 A spike moved a mean by 0.6 A, more
    than noCurrentA, and every later unheated half-cycle read as current (a false Er9 for ever); 8 is even so a stuck
    switch's +-I splits 4/4 around it. `std::ranges::sort` of those 8 cost 2.5 KB of clang release flash - an
    insertion sort 0.1 KB.
- **Board facts come from its KiCad project** (2026-11-01): `~/repos/jbc_solder_station_hw` (`kicad-cli sch export
  netlist` + a few lines of Python over the nets; `~/tmp/211_jbc_solder` is an older copy). VREFB = +2V5 (LM4040-2.5,
  U19); current: ACS725LLCTR-20AB (U18, 3.3 V part: +3.3VA) in TIP_COM, VIOUT -> PB09 (datasheet in
  `~/datasheeds/other/`); thermocouple: LT1789 (U16, Ref and Vs- at ground, RG = R40 10 k) with 1 MOhm to ground on
  each input (R38, R39). TC+ = TIP1_TC (J11.2) via R37 22 k and the ADG734 (U15, Tip1TcSw), TC- = TIP_SHELL (J11.1)
  via R45 22 k; TIP_SHELL also 1 MOhm || 100 nF to Earth (R46, C59) and +5VL through Q2 while SleepSw is set.
  **A pulled cartridge does NOT read ~0 °C** (corrected 2026-11-06, measured): Tip1Sw (Q13/Q14) is closed all the
  time, so TIP1_TC sits on the floating 24 V winding (AC2, orange); GND is the 12 V winding's bridge (D8), +5VL/GND_ISO
  the 4 V one's (D7) - the heater winding has no reference but those 1 MOhm.
  - **U16 is the LT1789IS8-10** (2026-11-07: the netlist's MOUSER_NO field, 584-LT1789IS8-10#PBF; the KiCad symbol
    is an AD620's): G = 10 x (1 + 200k/RG) = 210 with R40 (`~/datasheeds/other/LT1789.md`, 1789fc, "Setting the
    Gain"; `wget` with a browser user agent fetched it where curl and WebFetch time out). The factor's 3.42 mV/°C
    at the ADC (0.01115 °C per summed LSB) then means 16.7 uV/°C at the thermocouple, against 20-22 uV/°C forum
    figures for C245 - the station calibration settles it (plans/jbc_measurement_control/measurement.md).
  - Q2 (DMN61D8LQ) is an N-channel part (distributor listings) with its source on +5VL: as drawn its gate (+5VL or
    GND_ISO) never turns it on, and its body diode feeds the shell from +5VL all the time - SleepSw may do nothing
    (2026-11-07, unchecked on the board; the measurement plan's M0/M4 test it).
- The remote (below) cannot reach the latch: `failTimeOut`/`maxRuntime` are not tunables, a latched station refuses
  every set (`Ack refused`); only `ForceOutputs` (below) can switch the heater, never while latched.
- Everything else recovers by itself: a panic or fault runs the safe state, records, and the watchdog (2 s, no longer
  fed - `Panic::PanicReaction` is `OnPanic::Wait`, ApplicationConfig.hpp) resets the board; the idle standby
  (`standbyTimeOut`, 5 min) is left by a knob or a sleep/remove event (`Standby` -> `Sleep`), the tip's remove and
  sleep states by their signal; a refused EEPROM store is retried from the loop (`TempEeeprom::turn()`); unwritten
  fuse bits are tried again next boot.

- `src/UnBounce.hpp` became kvasir_devices' `Kvasir::Debounce` (2026-11-07, kvasir-libs drivers.md; test_examples 213):
  Application.hpp includes it, nothing uses it yet - candidates: Temperature.hpp's Tip1Sleep/Tip1Remove samples.

## On the bench

The station's bench notes - probe, the measured tip readings, the per-conversion trace line, the no-heat mode, the
loop's cost, the heater's timing (TC4 since 2026-11-07, src/HalfCycleTimer.hpp) - are in [notes/bench.md](notes/bench.md).
Read it before flashing or measuring the station.

## The remote (src/remote/, host/, tui/)

The remote's notes - wire, storing, transports, ForceOutputs, the calibration command, how to run and test it, its
cost - are in [notes/remote.md](notes/remote.md). Read it before changing the protocol, the tui or the fake station.
