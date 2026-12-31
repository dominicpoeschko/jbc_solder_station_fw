# jbc_solder_station_fw: notes for Claude

Soldering station firmware (ATSAMD21, src/). Read kvasir_work/CLAUDE.md first; this file: what is true for this
firmware only. On the `J-Link Pro` since 2026-12-29 (root board table; bench notes: "On the bench" below); runs owed before then:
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
  - LATCHED until a power cycle (a retry would heat on the same broken reading): `Er1` no rise from cold (+15 °C in 1.5 s
    at full power below 150 °C), `Er2` ~2.5 s of full power without a rise of 3 °C, `Er5` ~9 s of it without reaching the
    setpoint, `Er6` too little rise for the heater current from cold (3.3 °C per peak-A s over 20 A s) - these four only
    after the **sensor test** (dominic, 2026-12-29): the heater pauses <= 0.8 s; a reading that falls 10 °C lives, the heat
    went into a joint - on with it. No fall: asked once more after ~1 s of heat (Er5 ~4 s; Er6 not), then latched. In the
    simulation of the recorded C245 a lying sensor in open air is cut after 3-9 s, the tip below 700 °C. `Er3` raw ADC
    stuck (span <= 2 over 500 ms with >= 1/4 heated), `Er8` current sensor zero outside 1.47..1.83 V, `Er9` current > 0.5 A
    in 3 unheated half-cycles in a row (a switch that does not open: the safe state opens Tip1Sw).
  - HELD, clearing by themselves (dominic, 2026-11-01: a pulled tip must not latch): `Er4` over range (> 600 °C for 5
    conversions, not while removed; clears after 3 s at <= 550 °C without a break), `Er7` no current (< 0.5 A at the
    peak for 5 heated half-cycles; one probe half-cycle a second, clears when one draws), `Er11` second tool (below), `Er10` jumping (2026-11-06,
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
- **The guard's numbers are a real C245's since 2026-12-29** (notes/bench.md "The first heat after the repair"): 12.2 A peak, no
  PTC to speak of (-2 % at 330 °C) - the rules on a falling heater current (2026-11-07) are gone. The tests' plant is
  fitted to the recording (plans/jbc_measurement_control/fit_tip.py). Not caught: half the gain. The station has not
  yet shown the sensor test in a real joint.
- **Tip guard traps** (2026-11-01):
  - Feed it the power really APPLIED, not demanded: the 2026-10-30 rule saw "full" while the transformer limit held
    the heater off and would have latched a cooling transformer's station as "tip did not warm" (Er1: `out > 920 &&
    !inhibited`, Temp::fullPowerAbove; Er2/Er5 count only heated half-cycles' current).
  - The measuring pause (now HeatFrame.hpp: every 7th half-cycle unheated) reaches into every rule fed per
    conversion or half-cycle (2026-12-29, each found by a test): Er6's charge window ended at each pause and never judged;
    the idle allowance drained per reading was a seventh; a mean of 32 readings became 2 s long.
  - A test in the pause is blind while the tip is just being lifted off a joint (neither falls nor has risen): sweep the
    lift-off over every tenth of a second (heater_control_test "lifted off a big plane at any moment").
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
    (wrong: it does, it took channel 3's reading to the floor, 2026-12-29)
    (2026-11-07, unchecked on the board; the measurement plan's M0/M4 test it).
- The remote (below) cannot reach the latch: `failTimeOut`/`maxRuntime` are not tunables, a latched station refuses
  every set (`Ack refused`); only `ForceOutputs` (below) can switch the heater, never while latched.
- Everything else recovers by itself: a panic or fault runs the safe state, records, and the watchdog (2 s, no longer
  fed - `Panic::PanicReaction` is `OnPanic::Wait`, ApplicationConfig.hpp) resets the board; the idle standby
  (`standbyTimeOut`, 5 min) is left by a knob or a sleep/remove event (`Standby` -> `Sleep`), the tip's remove and
  sleep states by their signal; a refused EEPROM store is retried from the loop (`TempEeeprom::turn()`); unwritten
  fuse bits are tried again next boot.

- **The `channel` tunable (1..3, default 1) picks the one connector that heats** (2026-12-29, src/remote/Outputs.hpp): J11, J10 and J9 good with a C245 (24 V) and a C470
  (48 V), J9 only since the fixed frame
  (src/HeatFrame.hpp: reading, holder pulse and heat in fixed half-cycles; both tip 3 switches closed). U15's select for tip 2 is active LOW.
  J9-J11 share shell and COM, so a second plugged C245/C470 is heated through them with its own switch open (measured
  2026-12-29: two C245, only one switched: the other took 0.5 .. 0.9 of its temperature rise, 18 A peak): `Er11` (held, src/SecondTool.hpp) sees the second one by its
  thermocouple before any heat and every 2.2 s; two tools need a COM switch per connector. With the heated connector empty the same file scans the others for the tui's TOOLS card (notes/remote.md `Tools`). Tweezers and C470: plans/jbc_tweezers_48v.

- **A C120's thermocouple gives about half of what the C245's calibration expects** (measured 2026-12-29 after the tips had glowed at "300 °C": really ~570): `Tweezers::Scale`, real =
  2.02 x read - 4. Inside `Tweezers::Pair`, c120Rules, tests and older notes every temperature is AS READ. **An image older than that heats plugged-in tweezers to ~600 °C by itself.**
  A new cartridge type: measure its scale at a LOW setpoint first (plans/jbc_tweezers_48v/station/real_temp.py), never assume the C245's.
- **Tweezers (2026-12-29): channel 4 = AM120-A with two C120 in J9, through their own stand (it holds the two diodes), told from one tip by the station itself** (their diodes shift the two half-waves, `src/J9Tool.hpp`: no heat before that) (`src/Tweezers.hpp`, driven by
  `Temp::armsConversion`/`armsCurrent`): both tips run to 300 °C on the station, each regulated on its own. `tipSwitch(3)` would heat both arms as one C245: J9 is always selected as 4 first, 3 only after "one tip".
  Each arm has its own mains half-wave: `ZCD::edge` is the zero-cross pin's level since then (a toggle before: its meaning changed with every boot), a peak of the wrong sign turns the
  assignment round. `c120Rules` rest on guessed heat capacities. A weak sensor (a third of its signal) is found by a burst of heat, `src/PulseResponse.hpp`: `Er6`; log line "sensor asked". Arm A uses the one-tip `pid` and `guard`; ask `Temp::fault()`/`latched()`, not `guard`. Details: plans/jbc_tweezers_48v/PLAN.md.

- **A simulated tip needs the station's calibration** (2026-12-29): its +20 °C offset lifts the amplifier's floor to 32 °C, 94 .. 99 with a tweezers' half-wave shift. A rule that was right with
  the default calibration took that floor for a reading and tripped `Er6` falsely on cold copper; only the comparison of the power on the station (19 W) with the simulated one (27 .. 31) showed it.
  A weak tweezers' sensor is not looked for at setpoints below ~238 °C, nor in the stand.

- **J9's holder contact is sensed with `tip3Sw2` open** (`Protocol::tipSwitchNow`, measured 2026-12-29): closed it reads "in the stand" in the hand too.
- **A selection change restarts the guard's hold (Er10, 3 s): never let a hold cause a change** (2026-12-29): channel 3 went round 3 -> 4 -> 3 for ever. Ask for an
  input that opened AFTER the change (`J9Watch`, src/J9Tool.hpp).
- **24 or 48 V by itself since 2026-12-29** (`src/Cartridge.hpp`): the first 3 heated half-cycles at 24 V name the cartridge, a C470 gets
  48 V, 65 % at most and guard rules of its own; pulled, any fault, forced outputs: 24 V. Numbers, first runs, what is owed, the
  cable's colours, channels 2 and 3: plans/jbc_tweezers_48v/PLAN.md.
- **LED, digits, buzzer (2026-12-29): `src/Signals.hpp`** decides from the state (pure, `tests/signals_test.cpp`), `FrontPanel.hpp` puts it out; nothing there reaches the heater. The
  buzzer is TCC0 on PA21: the safe state takes the pin back (`BuzzerTone::safeActions`), a plain `clear()` would not silence it. plans/jbc_user_feedback/PLAN.md.
- `src/UnBounce.hpp` became kvasir_devices' `Kvasir::Debounce` (2026-11-07, kvasir-libs drivers.md; test_examples 213):
  Application.hpp includes it, nothing uses it yet - candidates: Temperature.hpp's Tip1Sleep/Tip1Remove samples.

## On the bench

- **The old working firmware is saved** (2026-12-29, read out of the repaired station: 0.1.0+63d39e9 of 2024-02-17, runs
  channel 1): `backup/station_2024-02-17_63d39e9/` (README: how to put it back) and a second copy in `~/backups/`. Never
  delete it: the image cannot be rebuilt for certain.

The station's bench notes - probe, the measured tip readings, the per-conversion trace line, the no-heat mode, the
loop's cost, the heater's timing (TC4 since 2026-11-07, src/HalfCycleTimer.hpp) - are in [notes/bench.md](notes/bench.md).
Read it before flashing or measuring the station,
and [notes/testing.md](notes/testing.md) before a test on it: the safety steps, the shared connection, the scripts, how inputs read.

## The remote (src/remote/, host/, tui/)

The remote's notes - wire, storing, transports, ForceOutputs, the calibration command, how to run and test it, its
cost - are in [notes/remote.md](notes/remote.md). Read it before changing the protocol, the tui or the fake station.
