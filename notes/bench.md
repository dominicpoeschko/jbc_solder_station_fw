# jbc_solder_station_fw: the station on the bench

Moved out of CLAUDE.md (its index) on 2026-11-06. Dated entries; correct a wrong one instead of adding a contradicting
one.

## The station and its readings (2026-11-06)

- **Probe `EDU`**: `JLINK_PROBE=EDU` in `build/CMakeCache.txt` since 2026-11-06 (dominic: the project's default; an
  environment `JLINK_PROBE` does not reach a configured tree - kvasir-bench probes.md).
  Target `sanitize` (variant added 2026-11-06: 69 KB flash). `python3 $K flash build sanitize` works through the
  printer; the remote's `duplex.0.sock` was gone after a later flash (kvasir-printer running-a-printer.md).
- **No cartridge in the handle: the raw tip conversions alternate with the mains polarity, ~10075 / ~55520 (112 /
  619 °C), and the two-sample mean the PID and Er4 see is a steady 365.7 °C** (schematic reason: board facts above).
  It looked plausible (above the setpoint, no heat) - only the raw values showed it. Before Er10 the boot heated 5
  half-cycles (the first single sample, 112 °C, asked for heat) until Er7; with Er10 it holds at 59 ms, nothing heats.
  **With a cartridge in (kp = kd = 0, ~10 s) the reading is steady - step 0-1 °C - but flat at 112 °C (raw ~10113)**,
  the same level as the bottom of the no-tip alternation (~10060): looks like the front end's floor (TC+ - TC- <= 0:
  a reversed thermocouple or an output floor/offset of ~0.39 V), not a temperature - a cooling tip would drift. 0
  heated half-cycles, no Er9 (no current > 0.5 A). dominic pulled it "since it got hot" - not from this station then.
  (A first reading here, "still alternating with a cartridge", was taken after he had pulled it: wrong.) The station's
  field fault fits: a reading stuck below the setpoint asks for full power until the fuse goes (before the tip guard).
  Find it in a .rttlog: `awk` the `remote.station` lines (raw/step) by time - the printer's history ends with it.
- **See per-conversion values**: the 10 Hz trace line (`remote.station`) carries `raw <min>..<max>` of the window's
  single conversions and `heater::step` (largest jump between two in a row, °C): `python3 $K metrics build sanitize
  --name heater --seconds 3`. `peek` cannot reach `heaterManager` (a local of main).
- **No-heat mode for a measurement**: `just tui --dump build/rtt_log/sanitize/duplex.0.sock set=2:0 set=4:0` (kp = kd
  = 0, RAM only - a reset brings the gains back; never `StoreTunables` it).
- Seen at every boot: SERCOM3 I2C `abort send addr=0x30 (NAK)` (the KTD2026 reset's documented answer); the "no
  answer from the bus in 2000ms" after it is fixed (below, "The I2C boot stall"); the diagnostics' `trafo=-` once (no
  MAX31820 reading yet).
- **The station off the probe** (2026-11-07 00:45): `status` "target not connected", `messages` `JLINK_Connect failed:
  -259` once a second after one `JLINK_ReadMemHW: 1`; a flash says "no target connected (the request is withdrawn)".
  Tell a power-off from a firmware fault by the last `heater timing` line: the mains went first (84 instead of 100
  offs, "1 crossings first"; a second before, the zero-cross interrupt 203 us late) - a hung firmware keeps SWD.

## The main loop's cost (2026-11-06)

- **`__udivmoddi4` was 18.9 % of the profile** (`python3 $K profile build sanitize --seconds 8`, ~2800 samples/s):
  the SysTick clock counts `int64` ticks at 48 MHz, so every `duration_cast` to us/ms/s is a 64-bit division in
  software (kvasir-debug cost.md). Three ran on EVERY loop turn: `noteTurn` (turn time to us), `Remote::Station::
  status()`'s `uptimeMs` and `latchInS` (built every turn for the change check). Now the turn maximum stays in ticks
  (converted in the 1 Hz Diagnostics) and `stamp()` fills the clocks and the pin readback only for a Status that goes
  out. Left, all rare: the PID update (10 Hz then; every half-cycle since 2026-11-07, ADC ISR), the zero-cross average (`/ (currentAverages + 8)`, 100 Hz),
  a sent Status, Diagnostics, the UART's per-frame `txTimeout` (chip_atsam_common Sercom_Usart.hpp), an NVM failure
  log.
- The display was rebuilt every turn (`SegmentDisplay::frame` 5.8 %, `Pca9956bSegments::show` 4.8 %, the device's
  compare, `setNumber`'s `__udivsi3` 2.6 %): `DisplayManager::turn` now updates at 100 Hz and formats the digits only
  when value or fault change; `setLed` hands a colour to the KTD2026 only when it changes.
- A Status went out on every ADC state change, ~200 a second (`Crc::calc` 3.9 %, most of both links' bytes):
  `sameStatus` leaves the ADC's cycle out.
- After: no divide helper in the top ranks; `now()` rose to ~20 % - it is a busy loop, its shares only move (the
  clock is what it spins on). Judge the turn time (Diagnostics `maxTurn`, 1123 us before), not the percentages.
- Later the same night (numbers on sanitize): CRC table (Protocol::Crc, 512 B), one clock read per ADC interrupt and
  the PID's dt as `duration<float>` (Pid's duration overload goes through nanoseconds: a 64-bit division), at most one
  heavy remote step per turn (telemetry or one link's report, the links take turns), the 1-Wire slots masked
  (kvasir_devices OneWire.hpp; 1 failed transaction a second before, 0 after). Result: ~8 800 turns/s (6 100 at the
  start), longest turn 330-430 us (740), ADC tip interrupt 93 us (126), Status no longer ~200/s.
- How the parts of a turn were timed (taken out again, it cost ~13 % of the loop): a lap timer (`Clock::now()` and a
  max per part) around each call of main's loop, Application::turn and Remote::Station::turn, reported at 1 Hz; every
  part's worst came out ~140 us = the ADC interrupt landing in it, the real costs ~80-90 us (telemetry, a link's
  frame). The ADC interrupt timed by kind in `AdcIsr::onIsr` (stays: `AdcIsr::worst`, in the 1 Hz line).
- The last sanitize run before the station went off (2026-11-07 00:35-00:45, no cartridge, Er10 held): 8 030-8 150
  turns/s, longest 356-413 us, tip+PID interrupt 137 us (93 us without the laps below), current 21 us; heater off
  590-611 us before the crossing.
- **The tip interrupt by part** (2026-11-07, sanitize, worst per second; a `Clock::now()` lap after each part, taken
  out again - it added ~40 us): reading 12 us (count to float °C, the two-sample mean), guard 10, window 14, the PID
  block 81 - its float dt from the ticks 25, `Pid<float>::update` 43, `ceil(out - 0.2)` 13. Soft float on the M0+:
  why the reading, the window and the PID went to integers that day (src/TipReading.hpp, the SDK's integral Pid).
- **No float in the firmware since 2026-11-07** (every image: `llvm-nm` finds no `__aeabi_f*`/`__*sf3`): the reading,
  mean, window and setpoint in 0.01 °C (src/TipReading.hpp: `count * 36536 >> 15`, heated half-cycles by compares;
  tests/tip_reading_test.cpp checks every input against the old float), the PID `Pid<int32, milli, ms>`
  (ApplicationConfig.hpp HeaterPid; modelled 396 cycles an update vs 2304 float, Kvasir_SDK plans/pid_fixed_point), the
  tip guard in integers (src/TipGuard.hpp: the current zero in 1/256 counts, mA by a Q16 multiply, the charge in mA x
  clock ticks, Er6 multiplied out). Measured (sanitize, no cartridge, Er10 held, worst per second): tip+PID interrupt
  93 us (float) -> 45 (integer PID, float guard) -> 28; current interrupt 21 -> 13 us; loop 8 100 -> 8 200 turns/s;
  release flash 37 860 -> 36 868 B. The 64-bit division routines stay (zero-cross warm-up, a sent Status's clocks,
  the UART's per-frame timeout). Owed: regulation with a cartridge (sam_board_runs.md "jbc integer tip path").
- **The zero-cross interrupt 102 us late** (2026-11-07, 203 us once the night before; usually 12-23 us): that second the
  switch-off read 507..682 us before the crossing. Cause: the MAX31820's 1-Wire slots masked interrupts (presence 70
  us, write-0 65 us), and the ADC interrupt (priority 1) went first once they were unmasked. Two fixes:
  - ZCD times a crossing at its edge (`ZCD::edgeAge` = TC4's count: the edge's event restarted it), so a late
    interrupt no longer moves the half-cycle averages; the margin metric uses TC4's count at the real switch-off
    (compare 1's interrupt included), not the schedule.
  - The 1-Wire unmasked and checked (`TempOneWireConfig`, ApplicationConfig.hpp; kvasir-libs bit-banged.md): its slots
    placed by `HalfCycleTimer::quietFor` between the mains-synchronous interrupts, timed on `Clock::ShortInterval`.
  After (sanitize, a minute, no cartridge): zero-cross interrupt <= 6 us late every second, switch-off 588-601 us
  before the crossing, 1-Wire 0 errors, ~3 slots restarted a minute (a read stretched to 21 us by I2C/UART/SysTick),
  transformer 23.5 °C, 8 336 turns/s.
- **Interrupt priorities** (2026-11-07, read from the station: NVIC ISER 0x00881410, IPR, SHPR3; lines DS40001882L Table
  11-3): ADC (23) 1, TC4 (19) 1 - equal on purpose, they share Temp's state without a lock -, EIC (4: zero-cross,
  encoder, button) 2, SERCOM1 UART (10) 3, SERCOM3 I2C (12) 3, SysTick and PendSV 0 (SysTick's overrun count is a
  few us), DMAC not enabled. Left as they are: with the edge timestamps and the unmasked 1-Wire nothing that matters
  waits on another interrupt.
## The heater's timing (2026-11-06/07)

- **TC4 is the half-cycle timer since 2026-11-07** (src/HalfCycleTimer.hpp, datasheet and errata facts there): the
  zero-cross event restarts it (EVSYS ch1, the ADC's start is ch0), compare 0 starts the current conversion at the
  peak, compare 1 switches the heater off 600 us before the next crossing - both in its interrupt (priority 1, as the
  ADC's). Before, the main loop polled both and was up to a turn (740 us) late. The main loop only backstops
  (`timerMisses`: a state the timer should have ended, 25 ms after the tip conversion). Measured: off 591-607 us
  before the crossing, 0 crossings before the off, 0 late offs, 0 misses (1 Hz `heater timing` line).
- **The zero-cross interrupt's work came 127 us after the edge**: the ADC's tip interrupt (priority 1, 33 us after
  the edge = the conversion) preempted the EIC handler (priority 2) inside ZCD's average, a 64-bit division by a
  runtime divisor (~30 us). The handler reads the clock first, so ZCD's times were right; a hook after the average
  was late and the tip interrupt read the previous crossing's values. Now a shift-based average after the warm-up
  (12 us); the timer is scheduled from `ZCD::onCrossing`, not from the tip interrupt. How it was found: TC4's count
  (time since the hardware edge, `HalfCycleTimer::count()`) read at the entry of each handler.
- The vendor SVD named the EVSYS users TC3..TC7 `TC0`..`TC4` (values right): renamed in chip_atsamd21 chip.svd.

## The tip reading (2026-11-07): the thermocouple switch was open

- **Tip1TcSw (PB5, ADG734 U15 channel TC+ of tip 1) was LOW from every boot** since the firmware built against
  chip_atsam_common b6d5ae5 (2026-10-27): HW::PinConfig had `makeOutput(Tip1TcSw)` and `set(Tip1TcSw)` in one list
  (kvasir-chip-sam eic-port.md). The amplifier saw TC+ on its 1 MOhm only: no cartridge gave the mains-polarity flip
  (TC- on the floating shell), a cartridge the flat 112 °C floor. Seen first in Status `out=` (ForceOutputs' pin
  readback), proved with PORT B OUT read through the printer after a reset. Fixed: `makeOutputInitHigh`. Tip1Sw had
  the same pair but switchOff() sets it every half-cycle. The 2026-10-30 field report ("tip did not warm") fits a
  station that read the floor at full power.
- **The I2C boot stall** (fixed 2026-11-07): main's loop never called the queued master's `::I2C::turn()` (no
  Hook::MainLoop here), so what was queued during the KTD2026 reset's NAK settle (the NAK is the part's documented
  answer) waited for the engine's 2 s timeout. Now called before `parts.turn()`: KTD2026 up 2 ms after the NAK, 5 of 5
  boots. rgb_rotary, psu_hmi and smart_hive run their own loops without the master's turn() too (kvasir-libs
  queued-masters.md).

## The heater loop (2026-11-07, not yet on a station)

- **The PID every half-cycle, the heat spread evenly with the mains polarities balanced** (Temp::adcCallback,
  since 2026-12-29 HeatFrame.hpp; kp 0.8, ki 1.0, kd 0.1 s, tau 100 ms; plans/jbc_measurement_control/control.md). Until then
  every 10 half-cycles with the on-cycles first: an odd count in the even window gave the transformer one half-wave
  of DC every window (0.46 A at a steady 450 °C idle). Simulated: 20 -> 350 °C 6.4 -> 2.6 s, overshoot <= 2.9 °C, no
  droop. Er2/Er5 judge rise for the heat since then (CLAUDE.md "tip guard").
- **Watch it** (1 Hz, main.cpp): `python3 $K metrics build sanitize --name heater --seconds 10` - `heater::pidP`,
  `pidI`, `pidD`, `pidOut` [‰ of full power]; `heatedPositive`, `heatedNegative` [1/s] and `netHalfCycles`
  [half-cycles] (the DC: must stay within +-1 for good); `currentZero` [counts]; `er2Owed`, `er5Owed` [mA s] (trips at
  160 000 / 480 000) and `er2Rise` [0.01 °C] (answers at 300); `peakMean`, `peakMax` [mA] (their own line, only with a
  heated half-cycle in the second); `offMeanPositive`, `offExtremePositive`, `offMeanNegative`, `offExtremeNegative`
  [mA] (since 2026-11-07, their own line: the unheated half-cycles' signed current per mains polarity - a switch that
  does not open, and which FET: plans/jbc_stuck_switch; no cartridge: +1 mA mean, 17 mA extreme).
- **The cartridge run owes**: cold 20 -> 350 and 450 °C with a small and a big cartridge (reach, overshoot against
  the simulated 2.6 s / <= 3 °C); `netHalfCycles` within +-1 throughout; a THT joint and a 30-40 s ground plane at
  350 °C without Er2/Er5, watching `er2Owed` (simulated worst 110 A s of 160 for a 60 J/K plane); the `adc isr worst:
  tip+pid` line (every conversion runs the PID now); the transformer temperature over 30 min at 450 °C idle against
  the burst before (DC).

## The first run of the new heater loop, ADC and calibration (2026-11-07, no cartridge, no-heat mode)

- **No heat with these defaults is `set=2:0 set=3:0 set=4:0`** (kp, ki, kd: ki is 1.0 now). Build 4e199422,
  sanitize, `ub` 0.
- **The ADC inside its clock spec changed the readings**: no cartridge, raw 1758 / 65520 a polarity (top rail), mean
  ~375 °C - at 6 MHz (DIV8, 16 samples) it was 10075 / 55520. The overclocked converter squeezed the range; the
  0.01115 °C factor was tuned there, so **no cartridge on this build before the calibration** (run sheet A/B,
  plans/jbc_measurement_control) and C6 (the heater's PTC, which the new Er2 judges by).
- Measured: tip result 418-457 us after the crossing, current 404 us after the peak (427 us computed);
  tip+PID interrupt 36 us (75 worst, the PID every half-cycle), current 15-50 us; loop ~7 970 turns/s, longest
  452-558 us (350-400 before: the remote's new 1 Hz tip/calibration/ADC lines are logged inside a measured turn);
  zero-cross <= 6 us late, switch-off 587-605 us before the crossing; 1-Wire 0 errors, a read slot restarted about
  every 2 s (21 us of 15: I2C/UART interrupts the gate does not see - Er10's blinking display); transformer 26.4 °C.
- **Every metric is an mp-units quantity** (src/MetricUnits.hpp for durations and rates; dominic: the printer scales
  them): `python3 $K metrics build sanitize --seconds 10` lists µs, Hz, c℃, d℃, m℃, mA s, ‰.

## Cartridge in or open loop, from a .rttlog (2026-11-09)

- **Tell "cartridge in" from "open thermocouple loop" by raw per 10 s**: `grep -a rawMin <file>.rttlog`, then awk
  the min of `rawMin`, the max of `rawMax` and the tip range per 10 s bucket of the first CSV field. With the ADC in
  spec, an open loop alternates ~1740 / 65520 (mean 375.0 °C, `tip::polarity` -711 °C, Er10 held). A cold cartridge
  on 2026-11-07 read steady ~1750 (19.5 °C). After Q10/Q14 came out (2026-11-09), the cartridge in read open:
  plans/jbc_stuck_switch/PLAN.md.
- **A PORT register read through the printer**: `uc_log_client.request(control_socket_path(<log dir>), req_read([(addr,
  4)]))`. PORT base 0x41004400, group stride 0x80, DIR +0x00, OUT +0x10, IN +0x20 (DS40001882 PORT). Tip1TcSw is
  PORTB OUT bit 5.
- `just tui --dump build/rtt_log/sanitize/duplex.0.sock until='^status'` with dominic's tui open printed only "link
  up" again and again, and gave no Status in 15 s (cause not checked).
- **The handle's connectors** (KiCad netlist, 2026-11-09):
  - J11 (TIP1, Mini-Fit Jr 2x2): 1 TIP_SHELL (TC-, the sense common), 2 TIP1_TC (heater end shared with TC+: Q14
    drain, R37), 3 TIP_COM (other heater end, U18 IP+), 4 not connected.
  - J5 (TIP1_SR): 1 T1_SLEEP, 2 T1_REMOVE.
  - dominic's handle cable has 6 wires. Green is the case: shorting white to it shows "in handle", orange to it
    shows "removed". Blue and the two reds are not yet assigned to J11.2 / J11.3.

## The first heat after the repair (2026-12-29, `J-Link Pro`, C245-126 on J11)

- **SWD only at 2 MHz** (`-DSWD_SPEED=2000`): at the default speed the DPIDR reads wrong (0x0BC13477 for 0x0BC11477) and
  the printer resets the station again and again (connect under reset). Set in `build/`, with JLINK_PROBE=177003572.
- **The switches are good**: no heat asked, cartridge in: <= 0.1 A at the peak in both polarities (12 A before the repair).
  Reading steady, 14-16 °C at room temperature: that is the amplifier's floor (~54 mV out), nothing below ~15 °C over
  the cold junction shows. Warm fingers cannot test it.
- **Er6 trips falsely on a real C245**: 12.2 A peak; the reading leaves the floor only 0.5 s after the heat starts, Er6 judges
  at 0.68 s (7.8 A s). From there ~100 °C within 0.5 s: 70 heated half-cycles (8 A s) ended at ~117 °C.
- **The reading right after a heated half-cycle is wrong** (4 samples, 62 us after the crossing): against its unheated
  neighbours +33 °C (sd 59, up to 199) in one polarity, -6 °C (sd 29) in the other; after an unheated half-cycle sd 5-7 °C.
  Likely the amplifier coming back from overload (12 A over the cartridge's 47 mOhm C1-C3 = 0.57 V at its input).
  At full power every conversion is such a one: the step to 350 °C ended in Er10 after 0.1 s (195 / 390 °C a polarity).
  It also feeds the PID wrong pulses: held 117-122 °C at a setpoint of 100.
- Data, one line a conversion: plans/jbc_measurement_control/data/2026-12-29_first_heat_100_200_350.csv.
- PA10/PA11 float while the MCU is in reset (no R64/R65 on this board): cartridge out before every flash.
- A held fault left its refused heat request standing: one half-cycle (12 A) at the release with output 0. Fixed in
  `HeatFrame::begin` (test in heat_frame_test.cpp).
- **Samples and pause compared** (same day, one C245, 200 -> 330 °C, one run each; switched at run time by a poked word):

  | | noise after an unheated half-cycle | peak over 330 °C | 320 °C reached |
  |---|---|---|---|
  | 64 samples + pause (every 7th half-cycle unheated, only readings after it count) | 1.0 °C RMS | +18 °C | 1.5 s |
  | 4 samples + pause | 5.2 | +39 | 1.5 s |
  | 4 samples, no pause | 5.4 | +35 | 1.2 s |
  | 64 samples, no pause | - | Er10 at once from cold | - |

  Taken: 64 + pause (now HeatFrame.hpp, AdcTiming `samples`). All of them sit 10-20 °C over the setpoint for
  seconds (the tip cools slowly in air): the PID's tuning is still the simulation's.
- **The C245's heater has no PTC to speak of**: 12.24 A cold, 11.99 A at 300-350 °C (-2 %). Er2/Er5 tell a joint from a lying
  sensor by a current falling >= 15 %: never seen here, so always the short budget, 35 A s = ~3.5 s at 12 A - and cold to
  350 °C alone takes ~35 A s (8-10 °C per A s). Er5 would latch on a normal heat-up; Er6's 8.4 °C per A s is too much too.
- Data: plans/jbc_measurement_control/data/2026-12-29_ab_samples_pause.csv.
- **New guard and gains on the station** (same night): 100, 200, 330, 350 °C in steps in open air, the first time at 350 °C, no
  fault, no sensor test, 0 sanitizer reports. Gains kp 0.4, ki 0.2, kd 0.1 (were 0.8 / 1.0 / 0.1): peak 14 °C over 200 and
  330 °C, 10 over 350 (18 before); then the reading swings 325..340 °C at 330. Data: .../data/2026-12-29_steps_new_gains.csv
  (the tui's telemetry, ~10 lines a second: `jbc_tui --dump <sock> until='^never'`, one client at a time).
- **The swing is the amplifier's memory of the heat**: against the fitted model a reading is off by -5 / -8 / -3 °C in the 1st /
  2nd / 3rd idle half-cycle after heat in the positive polarity (`ZCD::edge` 1), 0 / +2 / +2 °C after the other one, gone after
  ~6. So the first heat pulse at the setpoint makes the reading drop and asks for more heat.
- **Tip temperature against a Hakko 191-212 (type K) on the DMM6500** (same night; hand-held on the sensor, simulated cold
  junction 23 °C; Hakko: +-5 °C, +-3 °C from 300 °C): station / meter 204/198, 254/248, 304/292, 355/340, 405/388 °C -
  meter = 0.946 x station +5.4 °C (fits within 3 °C). One run; the second is below.
  Data: .../data/2026-12-29_hakko_191-212_curve.csv (its last step, 400 -> 300 °C, was cut off by the script: leave it out).
- **The swing's cause confirmed and removed in the simulation** (same night): the amplifier's memory put into the test's plant gives the
  station's picture (10 °C swing, 4 °C too hot on average, 10 °C overshoot). Now a reading counts after 3 idle half-cycles, under
  load after any idle one once 7 went by (since the evening a fixed frame, HeatFrame.hpp), and the gains are kp 0.3, ki 0.05, kd 0.1, tau 0.4 s:
  the simulated tip swings 2-4 °C, mean within 0.2 °C. Station run owed.
- **A flash keeps the STORED tunables** (EEPROM): after flashing new default gains the station still had tau 100 ms and the setpoint
  last used. Set them over the remote, or `defaults store`.
- **Watching together** (dominic's log and tui, Claude's scripts): `just log sanitize` in one terminal, `just tui
  build/rtt_log/sanitize/shared.0.sock` in another; tools/duplex_share runs in between (kvasir-bench printer-socket.md).
- **Second curve, with the settled readings and the new gains** (same night): the station's mean is within 0.5 °C (1.4 at the most) of its
  setpoint at 200..400 °C; the reading still swings, sd 1.8 °C at 200-250, 2.3 at 300, 4 at 350-400 (3.6 / 3.7 / 5.1 before) -
  less gained than simulated; the meter moves by 2-5 °C. Station / meter 200/207, 250/251, 300/293, 351/337, 401/383, back at
  300: 296. The two runs agree at 300-400 °C (a true 350 °C = 364 and 365 on the station), at 200 °C they are 10 °C apart (contact,
  and the handle's cold junction warms). **Calibration stored** from both: meter = 0.907 x station + 19.9 (`cal=22422@246.7,
  35875@382.7`; undo: `cal=default`). By its current (10.3 A cold) the cartridge of BOTH curves was the 245-944; the heat-up runs
  the model and gains come from were the 245-126 (12.2 A). The calibration is not checked on another cartridge yet. Data: .../data/2026-12-29_hakko_191-212_curve_2.csv.
