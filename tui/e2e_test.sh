#!/usr/bin/env bash
# jbc_tui --dump and --render against jbc_fake (the firmware's command handler and a simulated tip
# behind a unix socket): tunables set, clamped and refused, the tip heating to its setpoint, the
# holder, a station reset, the latch, the screen and its clicks (a tunable's dialog, the buttons), the
# debug page (outputs by hand: the keepalive, release on leave and quit, the dead man, select48V's
# confirm, the latch's refusal) and the suspects of a shorted or leaking FET.
#
# No step waits for a time: each waits for the line that shows the state it needs (`--dump until=`,
# waitLine), so a slow machine only takes longer. A line that never comes is a hang, ended by
# ctest's TIMEOUT; the "== step" lines say where. (psu302's tui/e2e_test.sh, the same rules.)
#
#   e2e_test.sh <jbc_fake> <jbc_tui> <work dir>
set -uo pipefail

fake=$1
tui=$2
work=$3
mkdir -p "$work"
sock=$work/duplex.0.sock
# a unix socket path holds 107 bytes
temp=""
if [ ${#sock} -gt 80 ]; then
    temp=$(mktemp -d)
    work=$temp
    sock=$work/duplex.0.sock
fi

failures=0
fail() {
    echo "FAIL: $*"
    failures=$((failures + 1))
}
expect() { # <file> <extended regex> <what>
    grep -qE "$2" "$1" || fail "$3 (no /$2/ in $1)"
}

fakePid=""
startFake() { # <args...>
    rm -f "$sock"
    "$fake" "$sock" "$@" >>"$work/fake.log" 2>&1 &
    fakePid=$!
    until [ -S "$sock" ]; do sleep 0.05; done
}
stopFake() {
    [ -n "$fakePid" ] && kill "$fakePid" 2>/dev/null && wait "$fakePid" 2>/dev/null
    fakePid=""
}
cleanup() {
    stopFake
    [ -n "$temp" ] && rm -rf "$temp"
}
trap cleanup EXIT

# <file> <extended regex>: until a line of the (growing) file matches
waitLine() {
    until grep -qE "$2" "$1" 2>/dev/null; do sleep 0.05; done
}

dump() { # <out file> <args...>: exit code in $?
    local out=$1
    shift
    "$tui" --dump "$sock" "$@" >"$out" 2>&1
}

echo "== no socket: says so, exit 1"
rm -f "$sock"
dump "$work/missing.txt"
[ $? -eq 1 ] || fail "exit code without a socket"
expect "$work/missing.txt" "no link" "the message without a socket"

startFake

echo "== the station says what it uses"
dump "$work/get.txt" until='^tunables solder temp=320 sleep temp=210 kp=0.300 ki=0.050 kd=0.100 tau=400' \
    until='^status state=' until='^diagnostics mains=10000/10000'
[ $? -eq 0 ] || fail "tunables, status and diagnostics"

echo "== a tunable set: acked, taken"
dump "$work/set.txt" set=0:350 until='^ack seq=100 ok' until='^tunables solder temp=350'
[ $? -eq 0 ] || fail "solder temperature to 350"

echo "== out of range: clamped, and the clamped value is what is used"
dump "$work/clamp.txt" set=2:99999 until='^ack seq=100 clamped to range' until='^tunables .* kp=5.000'
[ $? -eq 0 ] || fail "kp clamped"
dump "$work/kp.txt" set=2:300 until='^tunables .* kp=0.300'
[ $? -eq 0 ] || fail "kp back"

echo "== no such tunable: refused by the tui (exit 2) - a SetTunable has no form for it"
dump "$work/index.txt" set=99:1
[ $? -eq 2 ] && grep -q 'INDEX 0\.\.9' "$work/index.txt" || fail "bad index"

echo "== the sound: off and loud again"
dump "$work/quiet.txt" set=9:0 until='^tunables .* sound=0'
[ $? -eq 0 ] || fail "silent"
dump "$work/loud.txt" set=9:5 until='^ack seq=100 clamped' until='^tunables .* sound=2'
[ $? -eq 0 ] || fail "loud, clamped"

echo "== the channel: its own switch and thermocouple select (3: asked first what is in it), back to 1"
dump "$work/ch3.txt" set=8:3 until='^status .*out=(tipComSw,)?tip3Sw1,tip3Sw2,tip2TcSw,tip3TcSw1( |$)'
[ $? -eq 0 ] || fail "channel 3's outputs"
dump "$work/ch1.txt" set=8:1 until='^status .*out=(tipComSw,)?tip1Sw,tip1TcSw( |$)'
[ $? -eq 0 ] || fail "channel 1's outputs"

echo "== the tip heats up to its setpoint"
dump "$work/heat.txt" until='^telemetry tip=3[2-9][0-9]\.[0-9] .* set=350\.0'
[ $? -eq 0 ] || fail "tip at 350"

echo "== into the holder: Sleep at the sleep temperature, out again: Solder"
kill -USR1 "$fakePid"
dump "$work/sleep.txt" until='^status state=SLEEP .*flags=0x0[23]' until='^telemetry .* set=210\.0'
[ $? -eq 0 ] || fail "sleep"
kill -USR1 "$fakePid"
dump "$work/solder.txt" until='^status state=SOLDER'
[ $? -eq 0 ] || fail "solder again"

echo "== stored: kp and the solder temperature survive a reset, an unstored kd does not"
dump "$work/store.txt" set=2:450 store until='^ack seq=101 ok' until='^tunables .* kp=0.450 .* unsaved=-'
[ $? -eq 0 ] || fail "kp stored"
dump "$work/unsaved.txt" set=4:900 until='^tunables .* kd=0.900 .* unsaved=kd'
[ $? -eq 0 ] || fail "kd in use, not stored"

echo "== a station reset: seen, and the station starts with what is stored"
: >"$work/reset.txt" # here, not only in the child: waitLine must not match a line of the last run's file
"$tui" --dump "$sock" until='^station reset' >"$work/reset.txt" 2>&1 &
dumpPid=$!
waitLine "$work/reset.txt" '^status '
kill -USR2 "$fakePid"
wait "$dumpPid"
[ $? -eq 0 ] || fail "reset seen"
dump "$work/stored.txt" until='^tunables solder temp=350 .* kp=0.450 .* kd=0.100 .* unsaved=-'
[ $? -eq 0 ] || fail "the stored set after the reset"

echo "== a stored bad set undone: the defaults into the flash survive a reset, the solder temp stays"
dump "$work/bad.txt" set=4:4000 store until='^ack seq=101 ok' until='^tunables .* kd=4.000 .* unsaved=-'
[ $? -eq 0 ] || fail "a bad kd stored"
dump "$work/factory.txt" defaults store until='^ack seq=101 ok' \
    until='^tunables solder temp=350 .* kp=0.300 .* kd=0.100 .* unsaved=-'
[ $? -eq 0 ] || fail "the defaults stored"
: >"$work/reset2.txt" # here, not only in the child: waitLine must not match a line of the last run's file
"$tui" --dump "$sock" until='^station reset' >"$work/reset2.txt" 2>&1 &
dumpPid=$!
waitLine "$work/reset2.txt" '^status '
kill -USR2 "$fakePid"
wait "$dumpPid"
[ $? -eq 0 ] || fail "second reset seen"
dump "$work/after.txt" until='^tunables solder temp=350 .* kp=0.300 .* kd=0.100 .* unsaved=-'
[ $? -eq 0 ] || fail "the defaults after the reset"

echo "== the tip calibration: the default first, two points taken, out of range refused, F F and a reset survived"
dump "$work/cal0.txt" until='^calibration perCountQ15=36536 \(0\.0111499 °C/count\) offset=0\.00 °C calibrated=0'
[ $? -eq 0 ] || fail "the default calibration"
dump "$work/cal1.txt" cal=22000@250,30000@350 until='^ack seq=300 ok' \
    until='^calibration perCountQ15=40960 \(0\.0125000 °C/count\) offset=-25\.00 °C calibrated=1'
[ $? -eq 0 ] || fail "two points"
dump "$work/cal2.txt" cal=raw:1000,0 until='^ack seq=300 out of range, nothing changed'
[ $? -eq 0 ] || fail "out of range at the station"
dump "$work/cal3.txt" cal=1000@250,2000@350
[ $? -eq 2 ] && grep -q 'outside' "$work/cal3.txt" || fail "a gain past the limits refused by the tui"
dump "$work/calff.txt" defaults store until='^ack seq=101 ok'
[ $? -eq 0 ] || fail "F F with a calibration"
: >"$work/calreset.txt"
"$tui" --dump "$sock" until='^station reset' >"$work/calreset.txt" 2>&1 &
dumpPid=$!
waitLine "$work/calreset.txt" '^status '
kill -USR2 "$fakePid"
wait "$dumpPid"
[ $? -eq 0 ] || fail "reset with a calibration seen"
dump "$work/calkept.txt" until='^calibration perCountQ15=40960 .* calibrated=1'
[ $? -eq 0 ] || fail "the calibration after F F and a reset"
dump "$work/caldefault.txt" cal=default until='^ack seq=300 ok' \
    until='^calibration perCountQ15=36536 .* offset=0\.00 °C calibrated=1'
[ $? -eq 0 ] || fail "back to the default"

echo "== the screen, rendered once"
"$tui" --render "$sock" 140x40 until='^telemetry' >"$work/screen.txt" 2>&1
[ $? -eq 0 ] || fail "render"
expect "$work/screen.txt" "JBC +station remote" "the title"
expect "$work/screen.txt" "live" "the link live"
expect "$work/screen.txt" "TUNING" "the tuning card"
expect "$work/screen.txt" "solder temp +350 °C" "a tunable row"
expect "$work/screen.txt" "all stored" "the store state"
expect "$work/screen.txt" "DIAGNOSTICS" "the diagnostics card"
expect "$work/screen.txt" "mains +50.00 Hz" "the mains frequency"
expect "$work/screen.txt" "tip calibration +0\.0111499 ℃ a count, offset 0\.00 ℃" "the calibration row"

render() { # <out file> <args...>: the screen headless after the steps; exit code in $?
    local out=$1
    shift
    "$tui" --render "$sock" 140x40 for=30 "$@" >"$out" 2>&1
}
forces() { # <regex>: how many ForceOutputs lines of the fake match
    grep -cE "$1" "$work/fake.log"
}

echo "== a click on a tunable marks it, a second opens its dialog: typed, Set, taken"
# with its spaces: the bar shows the socket's path, and a mktemp name can hold any two letters
render "$work/dialog.txt" click='kp   ' click='kp   ' shows='Set kp' keys='0.45\r' until='^tunables .* kp=0\.450'
[ $? -eq 0 ] || fail "kp set through the dialog"
dump "$work/kp2.txt" set=2:300 until='^tunables .* kp=0.300'

echo "== the buttons: Clear counters and Refresh answered"
render "$work/buttons.txt" click='Clear counters' until='^ack seq=[0-9]+ ok' click='Refresh' until='^ack seq=[0-9]+ ok'
[ $? -eq 0 ] || fail "the buttons"

echo "== the debug page: a click forces, the station shows it, the keepalive holds it past the 2 s hold"
: >"$work/fake.log"
render "$work/debug.txt" keys='\t' shows='DEBUG: OUTPUTS BY HAND' click='station@tipComSw' \
    shows='click: heat!' click='click: heat!' until='^status .*forced=tipComSw out=tipComSw' shows='kept [4-9] times' until='^status .*forced=tipComSw'
[ $? -eq 0 ] || fail "forced and kept"
expect "$work/debug.txt" "tipComSw +PA10 +ON +forced +high" "the row: ON, forced, the pin high"
[ "$(grep -m1 '^force ' "$work/fake.log" | grep -c 'mask=0x1 values=0x1')" -eq 1 ] || fail "tipComSw: nothing sent before the second click"
expect "$work/debug.txt" "heater circuit is closed by this tui" "the heat warning"
[ "$(forces '^force mask=0x1 values=0x1 hold=2000')" -ge 4 ] || fail "keepalives with a 2 s hold"
expect "$work/fake.log" "^force mask=0 values=0" "released when the render ended"
grep -q "hold over" "$work/fake.log" && fail "a hold ran out while the page held it"

echo "== leaving the debug page releases everything"
: >"$work/fake.log"
render "$work/leave.txt" keys='\t' click='station@tip1TcSw' until='^status .*forced=tip1TcSw' click=Station \
    until='^status .*forced=- '
[ $? -eq 0 ] || fail "released on leaving"
expect "$work/fake.log" "^force mask=0x80 values=0" "tip1TcSw forced low first"
expect "$work/fake.log" "^force mask=0 values=0" "then mask 0"

echo "== quitting releases everything"
: >"$work/fake.log"
render "$work/quit.txt" keys='\t' click='station@sleepSw' until='^status .*forced=sleepSw' keys=q until='^status .*forced=- '
[ $? -eq 0 ] || fail "released on quit"

echo "== the dead man: a tui killed while it forces leaves the station releasing by itself within 2 s"
: >"$work/fake.log"
"$tui" --render "$sock" 140x40 for=60 keys='\t' click='station@tip2Sw' until='^status .*forced=tip2Sw' \
    shows='never on the screen' >"$work/deadman.txt" 2>&1 &
renderPid=$!
waitLine "$work/fake.log" '^force mask=0x4 values=0x4'
kill -9 "$renderPid"
wait "$renderPid" 2>/dev/null
dump "$work/deadman_after.txt" until='^status .*forced=- '
[ $? -eq 0 ] || fail "released after the tui died"
expect "$work/fake.log" "force released: hold over" "the station's own hold ended it"
grep -q "^force mask=0 " "$work/fake.log" && fail "a release from a killed tui"

echo "== select48V: the first click arms, only the second sends 48 V"
: >"$work/fake.log"
render "$work/48v.txt" keys='\t' click='station@select48V' shows='click: 48 V!' click='click: 48 V!' \
    until='^status .*forced=select48V'
[ $? -eq 0 ] || fail "48 V after the second click"
[ "$(forces '^force mask=0x20 values=0x20')" -ge 1 ] || fail "select48V high sent"
[ "$(head -1 "$work/fake.log" | grep -c 'mask=0x20 values=0x20')" -eq 1 ] || fail "nothing sent before the confirm"
stopFake

echo "== a shorted Q10: Er9 latches, the suspects name it; Q10 and Q14: the banner"
startFake stuck=Q10
dump "$work/q10.txt" until='^status state=SHUTDOWN .*tipFault=9' until='^diagnostics .*stuck=-12200@\+:3/0 stuckOut=tip1Sw,tip1TcSw'
[ $? -eq 0 ] || fail "Er9 on Q10"
render "$work/q10screen.txt" keys='\t' shows='Q10 shorted'
[ $? -eq 0 ] || fail "the suspects name Q10"
render "$work/q10refused.txt" keys='\t' click='station@tipComSw' click='click: heat!' \
    shows='refused: the station is latched'
[ $? -eq 0 ] || fail "a force refused while latched, and shown"
stopFake
startFake stuck=Q10,Q14
render "$work/backup.txt" keys='\t' shows='Er9 and current still flows'
[ $? -eq 0 ] || fail "the backup switch fails too: the banner"
stopFake
startFake leak=Q9
render "$work/leak.txt" keys='\t' shows='starting to leak'
[ $? -eq 0 ] || fail "a leaking FET"
expect "$work/leak.txt" "Q9" "the leaking FET named"
stopFake

echo "== a tool in another connector: found, followed, named and heated without a click, a C470 on 48 V"
startFake tool=2:C470
dump "$work/found.txt" until='^tools selected=1 J11=empty J10=tool:27\.0 J9=empty' until='^status .*tipFault=10' \
    until='^tunables .* channel=2' until="^status .*led=found show='CH.2'"
[ $? -eq 0 ] || fail "the tool found in J10 and followed"
render "$work/heat.txt" until='^tools selected=2 J11=empty J10=tool .*type=C470 supply=48' \
    until='^telemetry .* peak=11\.[0-9]+/[1-9]' shows='told by'
[ $? -eq 0 ] || fail "heated by itself"
expect "$work/heat.txt" "CH2 J10 +C470 +48 V, told by 5\.9 A" "its row"
expect "$work/heat.txt" "J10: a C470" "the event"
expect "$work/heat.txt" "POWER ≈ W" "the power graph"
expect "$work/heat.txt" "CURRENT A" "the current graph"
dump "$work/ready.txt" until="^status .*led=ready show='3[0-9]\.?[0-9]' sound=ready" ||
    fail "ready: green, the temperature, the tone"

echo "== tweezers in J9: told by the station, two temperatures, a graph an arm or one for both"
stopFake
startFake tool=3:tweezers
dump "$work/asked.txt" until='^tools selected=4 .*J9=tool armB=tool type=\S+ ' \
    until='^tools selected=4 .*J9=tool armB=tool type=C120' until="^status .*show='CH3"
[ $? -eq 0 ] || fail "asked, then known as tweezers"
render "$work/tweezers.txt" until='^telemetry .* tipB=.* peakB=[0-9.]+/[1-9]' shows='tweezers 2x C120'
[ $? -eq 0 ] || fail "the tweezers heat"
[ "$(grep -c 'TEMPERATURE °C' "$work/tweezers.txt")" -eq 2 ] || fail "a temperature graph an arm"
render "$work/overlay.txt" shows='A and B apart' keys='v' shows='━ arm A  ━ arm B'
[ $? -eq 0 ] || fail "both arms in one graph"
render "$work/duty.txt" keys='567' shows='DUTY %'
[ $? -eq 0 ] || fail "another choice of graphs"
grep -q 'POWER' "$work/duty.txt" && fail "the power graph switched off"
stopFake

echo "== latched: SHUTDOWN, every change refused, Get still answered"
startFake latch=1
dump "$work/latch.txt" until='^status state=SHUTDOWN .*flags=0x0[89].* latchIn=0'
[ $? -eq 0 ] || fail "latched"
dump "$work/refused.txt" set=0:300 until='^ack seq=100 refused \(latched\)'
[ $? -eq 0 ] || fail "set refused while latched"
stopFake

if [ $failures -ne 0 ]; then
    echo "$failures failure(s); logs in $work"
    exit 1
fi
echo "all passed"
