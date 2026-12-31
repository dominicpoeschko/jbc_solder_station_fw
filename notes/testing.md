# jbc_solder_station_fw: testing on the real station

How the runs of 2026-12-29 were done, and what bit. The state of the work and what is open: plans/jbc_tweezers_48v/PLAN.md
("Where it stands"). Dated entries; correct a wrong one.

## Before anything

- **Every connector empty before every flash**: PA10/PA11 float while the MCU is in reset (no R64/R65). Check it, do not only ask: twice
  something was still plugged in. `inputs.py` (below) must read ~360 everywhere; **682 in an empty connector = a tool in another one**.
- **After a flash or a power cycle the station heats a tip in CH1 by itself** (channel 1, the stored temperature). For a test: gains to 0 at once
  (`off_after_boot.py`) and read back. Gains 0 = no heat; they live in RAM, a reset brings the defaults back.
- **`set=0:T` (solder temperature) is STORED**, everything else is not: a test at 160 °C left 160 as the power-on temperature. Set it back to 300 at the end.
- Tell dominic before each heating (selection dialog), one step per dialog: "answer only once it is plugged in". The tip touches nothing.
- The 1 h latch: `latchIn` in the status; below ~150 s start no run. A latched fault (Er1, 2, 3, 5, 6, 8, 9) needs a power cycle.
- One tool plugged in, except to test Er11.

## The connection, shared with dominic

- dominic runs `just log sanitize`; `python3 -B tools/duplex_share/duplex_share.py <...>/duplex.0.sock` (kvasir-bench printer-socket.md) offers
  `build/rtt_log/sanitize/shared.0.sock` to several clients. His tui: `just tui build/rtt_log/sanitize/shared.0.sock`; restart it when the protocol
  or the tunables changed.
- His `just log` keeps a ninja alive in `build/`: `just tidy` waits for it for ever, use `just tidy --changed --no-build`.
- A single `--dump ... until='^tunables'` can come back empty: ask up to three times before concluding anything.

## The scripts: plans/jbc_tweezers_48v/station/ (`python3 -B`)

| script | heats | what |
|---|---|---|
| `inputs.py` | no | every connector's thermocouple input, with each one's tip switch closed in turn; the empty check |
| `off_after_boot.py 20` | no | waits for the fresh boot, gains to 0, read back |
| `holder.py 45` | no | every change of sleep and remove |
| `heat.py CH 100:8 200:8` | **yes** | steps, recorded to `runs/*.csv`; off on a fault, at setpoint + 60 or 460 °C, and at the end |
| `watch_guard.py CH 100 45` | **yes** | asks for heat and prints every fault change while tools go in and out |
| `settle.py` | no | how long a connector's input needs after its tip switch closes, 100 ms windows |
| `found.py SECONDS` | no | every change of what the station finds plugged in where, only watching |
| `outs.py SECONDS` | no | which switches the station closes, from its Status reports |
| `frames.py N`, `shift.py FILE` | no | tweezers: every single conversion of the last N frames out of the log; the half-wave shift and wrong readings in such a table |
| `combos.py`, `ripple.py` | no | J9 with tweezers: every tip switch and thermocouple select; how far each arm's reading shifts with the mains half-wave |
| `arms.py [ms]` | 0.1 s an arm | tweezers with ONE tip: forced heat through each arm's switch, current per half-wave (are the diodes there, which way) |
| `tweez.py T:s ...` | yes | tweezers on channel 4, both arms recorded; off at a fault or 60 °C over |

`--sock <path>` points them at `just fake <path>`: try a changed script there first. `heat.py` counts a tip still hotter than setpoint + 60 as too hot.
They read the text of `jbc_tui --dump`; a changed line there breaks them.

## Reading the inputs

- An empty input: one mains polarity at the rail (raw 65520), the other anything (0 .. 62000); the two-sample mean shows ~360. A cold tip: 32-37
  (the amplifier's floor, not a temperature). A plugged tip reads open too while ALL tip switches are open.
- The heated connector empty: the others read open or nonsense whatever is in them.
- U15's select for tip 2 is active LOW, and the board has a patch there (dominic): trust readings, not the schematic.
- CH3 needs both of its tip switches closed, or the SleepSw pulse hides the thermocouple for ~10 half-cycles.
- A DMM on the wrong wire cost two runs (125 kOhm = HI on red 1 instead of green): name the wire for each clamp in the dialog, and
  measure a connector known to be good first.
- By the cable at the back: blue = COM (3), green = shell (1), red 1 = TC (2), red 2 = pin 4, thin white = sleep, thin orange = remove.
