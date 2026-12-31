# jbc_solder_station_fw: the remote

Moved out of CLAUDE.md (its index) on 2026-11-07 (its budget). Dated entries; correct a wrong one instead of
adding a contradicting one.

## The remote (written 2026-10-30)

- **Wire**: `src/remote/Protocol.hpp`, aglio `Packager` frames (start 0x1BC0, u8 length, CRC-16/CCITT-FALSE in
  software, MaxSize 96), shared by firmware, host and tests. Every quantity typed (2026-11-07, `src/remote/Units.hpp`:
  chrono durations, mp-units temperatures and gains, narrow reps - aglio sends the number). Commands: `Get`,
  `SetTunable{seq, value}` (`value` a `Remote::Tunable` variant: its alternative's index is the tunable's - one past
  them does not decode), `ResetTunables`, `StoreTunables`, `ClearCounters`, `SetCalibration`; reports: `Telemetry`
  (10 Hz, aggregated in the ADC ISR: `Temp::Window`/`take()`), `Status` (on a change of state, flags, LED, preset,
  fault or force - not the ADC's cycle, 2026-11-06 -, at least every 1 s; `uptime` going back = a reset), `Diagnostics` (1 s), `Tunables{values, stored}`, `TipCalibration`, `Ack{seq}`. Settable values and ranges:
  `src/remote/Tunables.hpp` (`Values`, `info<I>()`; a host's editor uses `view(i)`/`rawAt` - counts in the shown unit;
  static_asserts in `Remote.hpp` pin the defaults to `heaterGains`/`TimingConfig.hpp`).
- **Tunable `channel`** (index 8, 1..4, default 1, 2026-12-29): the one connector that heats. **Follows the tool by itself** (`Remote::followTool`, 10 Hz): the
  selected connector empty and exactly one other with a tool -> that one; J9 always as 4 first (no heat), which becomes 3 once the readings say "one tip"
  (src/J9Tool.hpp), and 3 goes back to 4 at every pull. A set to 3 or 4 therefore ends where the tool in J9 says; scripts that `set=8:3` with J9 empty stay at 4. Not
  while outputs are forced, latched or the changer's signal is there. Every change: heater off, 24 V, cartridge named anew. Stored only by `StoreTunables`.
- **The front** (`src/remote/Front.hpp`, 2026-12-29): `Status.front` (three characters, points, blink, the LED's look) and `Status.sound` (the last tune);
  `led=ready show='32.0' sound=ready` in `--dump` (the point behind a digit = the connector). The fake station runs the same `Signals.hpp`. **A changed report needs
  the new tui**: an old one, still running, does not decode it - restart it after the flash. Tunable `sound` (index 9) changed the stored layout: the first boot after it starts with the defaults.
- **`Tools`** (2026-12-29, dominic: "wo wurde eine spitze erkannt und welche"): per connector unknown / empty / tool, the readings of the others,
  arm B, the cartridge's type with the current that named it, 24 or 48 V. Sent on a change, once a second, on `Get`; `tools ...` in `--dump`. The heated
  connector's state is Er10's, debounced (src/HeatedSocket.hpp); the others' come from the second-tool looks, and with nothing in
  the heated one from a **scan** (src/SecondTool.hpp): each of the others through its own tip switch and select, common switch open, no heat. Two traps, both green in
  the tests and blind on the station (2026-12-29): `switchOff()` runs before EVERY crossing and wrote the heated connector's tip switch back, so the
  scanned one was closed for 5 ms at a time (now `SecondTool::atRest`; see it in the Status `out=` while it scans); and the input keeps showing the state
  before for up to 0.1 s after a changeover (`station/settle.py`): 200 ms on each. Both others are read every ~0.9 s. A type
  is known only after heating (3 half-cycles) in the selected connector; tweezers by their diodes, without heat (src/J9Tool.hpp).
  The scan's trap (found by tip_guard_test): a frame between two scans is no look, and Er10 can clear inside it - such a frame must plan no heat
  (`frame.begin(0)`), else a cartridge pushed in is heated before the others were looked at.
- **Stack** (2026-12-29): the static bound counts ADC and TC4 as nesting (same priority, never do): 10612 B - 1112 = 9500 of 9464 linked in sanitize, 808 of
  them a fault taken at the deepest point. `takeTools` is noinline for that (inlined +64 B); the telemetry block out of line made it worse (its log line then
  sits a frame deeper). Measure with `kvasir_bench.py stack` after a change here.
- **Telemetry `current`** (and `armB.current`): the heated half-cycles' mean peak in 100 ms, how many, and `clipped` (at the ADC's end: arm A's
  13.2 A is a lower bound); `--dump`: `peak=12.10/5`, `peakB=`, `+` = clipped. The power graph is an estimate: nominal 24 / 48 V x peak / sqrt 2.
  A forced output stops the loop's heating: a switch's effect on the reading WHILE it regulates needs a firmware change, not `force=`.
- **Storing** (dominic, 2026-10-30: an explicit store): a set is used at once and lives in RAM; `StoreTunables` (tui
  `s`) writes all to the EEPROM emulation (`TempEeeprom`, record `StoredSettings{Remote::Values}`), loaded at boot
  (`Remote::sanitized`: clamped; no valid record = defaults). The solder temperature alone is stored on every change,
  remote or knob press, as before. Undo a stored bad set with the tui's `F F` (or "Defaults → flash", `--dump
  defaults store`): `ResetTunables` then `StoreTunables` - every tunable but the solder temperature. No keepalive: the
  station never depends on a host (dominic). The tip calibration (`SetCalibration`, tui `--dump cal=`) is stored at
  once in its own record (`CalEeprom`): F F never touches it.
- **Transports, both at once**: RTT duplex channel "control" (256 up / 128 down, `kvasir_config.hpp`; the printer
  serves it as `build/rtt_log/<target>/duplex.0.sock`) and SERCOM1 USART 115200 8N1, TX PA18 = SERCOM1/PAD[2], RX PA19
  = PAD[3] (D21 Table 7-1, mux C), DMA channel 0 (`RemoteUart`, ApplicationConfig.hpp). The SAM USART sends by DMA
  from the caller's bytes: `Remote::Link` packs the next report only when `Transport::idle()` (txIdle) - packing over
  bytes still in flight corrupts the frame.
- **`ForceOutputs{seq, mask, values, hold}`** (dominic, 2026-11-06: "direct control over some gpios" to find the
  defect): drives `src/remote/Outputs.hpp`'s 11 outputs (common, tip 1-3 switches, select48V, SleepSw, the ADG734 TC
  switches) for <= 10 s, then the station releases them itself; mask 0 releases. While any is forced the loop does
  not heat or write a forced pin (`Temp::force`); the tip guard still judges, the forced common + tip 1 switch
  counting as heating; a latched guard trip (safe state), the transformer limit and the latch end it; refused while
  latched. Status `forced` + `outputs` (pins read back). `just tui --dump <sock> force=tip1TcSw:0@5000`, `release`.
- **Run it**: `just log debug` + `just tui`, or `just tui /dev/ttyUSB0`; no board: `just fake` + `just tui
  /tmp/jbc_fake.sock` (SIGUSR1 = holder, SIGUSR2 = reset). Scripts: `just tui --dump [path] set=I:V until=REGEX`;
  screen as text: `just tui --render [path] 140x40 [until=REGEX | shows=REGEX | keys=TEXT | click=TEXT[@ROW] ...]`
  (2026-11-07: the real screen headless against the live link - until= a report line, shows= a screen line,
  `click=station@tipComSw` the button on that row; it waits first until the station said everything). Tests: `just
  test` (protocol, handler, model, suspects, pacer, graphs), `just tui-test` (e2e against jbc_fake, ~20 s).
- **The fake's tools** (2026-12-29): `just fake <sock> tool=2` (1 = J11, 2 = J10, 3 = J9) puts the tool there whatever is selected: Er10 and a
  found tool until it is selected; `tool=2:C470` one that is named and put on 48 V.
- **The fake's faults** (2026-11-07, tui/fake_station.cpp): `just fake /tmp/jbc_fake.sock stuck=Q10` (Q9 Q10 Q13 Q14,
  `common`/`tip1` = both FETs; `stuck=Q10,Q14` = the backup fails too) shorts it 1 s after boot - Er9 trips as the
  firmware's (3 unheated half-cycles of one polarity), Diagnostics `stuck` and `offCurrent` filled; `leak=Q9` 0.8 A
  in every other half-cycle of its polarity (no Er9); `status=100` a Status every half-cycle (the station's worst
  case, for measuring a host). It prints every ForceOutputs it gets and `force released: hold over`. Its current is
  the ACS725's sign: a "positive" half-cycle gives a negative current (as the station's Q10 run).
- **The tui by mouse** (2026-11-07, dominic: "mouse support is bad ... buttons need to look like buttons"; the uc_log
  window's look, tui/Theme.hpp + Views.hpp): tabs (Station, DEBUG) and Refresh/Quit in the second row; a tunable row
  click marks it, a click on the marked row opens its dialog (field, choices, Cancel / Set, a click beside closes);
  -1 +1 -10 +10 Set… Default, Store / Defaults / Defaults → flash (two clicks), the graph's window, Clear counters
  are buttons; every key hint in the bottom line is a click; the wheel moves the mark. Unmapped keys are swallowed:
  Space or Enter would press the button a click focused, Escape would end the loop.
- **The debug page** (2026-11-07, dominic: "buttons to control the fets by hand"; Tab or the DEBUG tab): one button per
  output (Outputs.hpp) - a click forces it to the other level than idle, the next to the other one; `free` gives it
  back; columns: what this tui forces, the station's Status.forced (forced/own), the pin read back (amber when it
  does not read what is forced), the part. Keys: up/down, Space/Enter toggle, Backspace free, `a` release all,
  Esc/Tab leave. While anything is forced the tui sends the same ForceOutputs (every forced bit: each one replaces the
  whole force) every 1 s with a 2 s hold - a dead, hung or closed tui leaves the station releasing within 2 s (the
  station still depends on no host). Temp::force on a repeat: forcedUntil from now, released bits none, the forced
  pins written to the same level - no glitch. Leaving the page, Quit, q, Escape or Ctrl+C (main after the loop)
  send mask 0. `select48V` high takes a second click (`click: 48 V!`; plans/jbc_stuck_switch: never force it while a
  24 V switch may be shorted). A refusal (Ack refused: latched, or the transformer limit) ends the hand control and
  says why; so do a station reset, a new link, a link not live (3 s). tipComSw ON with tip 1 selected closes the
  heater circuit: a red line says the tip heats at full power, and tipComSw high takes a second click too (`click:
  heat!`; dominic, 2026-11-07).
- **Suspects** (2026-11-07, tui/Suspects.hpp, both pages): the fault's causes (TipGuard.hpp, CLAUDE.md), Er9 named from
  Diagnostics `stuck` (the open switch from its pins: tip1Sw high = COMMON_SW, tipComSw high = TIP1_SW; one polarity:
  positive = Q9 / Q13, negative = Q10 / Q14), the off current per polarity (red at 500 mA), "starting to leak" without
  a fault, and a red banner when Er9's safe state did not stop the current (from the second Diagnostics with `stuck`:
  TIP1_SW conducts too, Q14 / Q13 or U25 / U3 Y4 - pull the tip). The last raw current sample is shown from the
  ACS725's NOMINAL zero (the station's measured zero is not reported).
- **Frames** (2026-11-07, dominic: "the tui lags very heavy"): the link thread puts reports in an inbox, frames are
  paced at 30/s (tui/Pacer.hpp, uc_log's FramePacer), cards are components that change on their own, the chart's runs
  plain `td`s, the heater line from the Telemetry (the Status flag flips every half-cycle). Measured in tmux 140x40
  against jbc_fake, `perf stat -t <tui pid>` over 8 s: Status every half-cycle (`status=100`, 111 reports/s): 4.88 G
  instructions, 40 % of a core before -> 0.94 G, 9 % after (29 frames/s); the normal rate (35/s): 1.63 G, 15 % ->
  1.0 G, 9 %. The rest is RTXUI's paint and layout per drawn frame. `JBC_TUI_STATS=1` prints the UI thread's cost at
  the end. The tree was -O3 already (build_tui's cache showed an empty CMAKE_BUILD_TYPE; the CMakeLists' `set(...)`
  applied anyway - compile_commands.json is the check; it is in the cache now).
- **The tui is on RTXUI v0.1.5 since 2026-11-24, v0.1.4 since 2026-11-07** (v0.1.1 before; tui/CMakeLists.txt): 0.1.4 collapses runs of
  spaces, and the screen's texts pad with them (`"live  path"`, the tunables' `"  "` marker, `"0 in  0 out"`), its
  latch `<progress>` too - so the template's `self` has `white-space: pre-wrap` and the one-line boxes `pre`, never
  `normal`/`nowrap` (kvasir-printer/rtxui-traps.md). Bump check: `jbc_tui --render j.sock 140x40 until='^telemetry'`
  against `jbc_fake j.sock` with the old and the new build, `diff` (identical but for live counters on 2026-11-07).
- **Cost** (2026-10-30, clang): flash debug 30.5 -> 38.0 KB, release 22.7 -> 29.8 KB; RAM: release had no RTT block
  before (no log strings), now holds it (~5 KB: the 512/4096 log rings + 384 duplex) - stack left 10.0 KB release,
  9.8 KB debug.
- Every hardware run of it is owed (`plans/refactor_analysis/sam_board_runs.md`, "jbc remote").
