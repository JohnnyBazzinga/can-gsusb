#!/bin/sh
# Copyright 2026 can-gsusb contributors
# SPDX-License-Identifier: Apache-2.0
#
# Target test: the virtual bus transport (-t vbus), two driver instances
# wired to each other. Runs on QNX 8.0 as root, needs no CAN hardware.
#
#   test_vbus.sh [dir]
#
# dir holds can-gsusb, qcandump and qcansend (default: the directory of this
# script). canctl must be in PATH. CAN units 0 and 1 must be free. ham is
# started if it is not running yet, and left running.
#
# Environment:
#   CAN_GSUSB_ARGS   extra driver options, e.g. "-U 77:77"
#   LAUNCHER         words to start the driver with, with a full path, e.g.
#                    "/proc/boot/on -T can_gsusb_t"; also passed to the
#                    driver as its restart prefix (-P) in the HAM case

dir=${1:-$(dirname "$0")}
drv=$dir/can-gsusb
failed=0
out=/tmp/test_vbus.$$

unit_pid() { pidin -f aA | awk -v u="$1" '{ for (i = 2; i < NF; i++) if ($i == "-u" && $(i + 1) == u && $0 ~ /can-gsusb/) { print $1; exit } }'; }

# wait_until <seconds> <command...>: true as soon as the command succeeds
wait_until() {
    n=$(($1 * 5)); shift
    while [ $n -gt 0 ]; do
        "$@" >/dev/null 2>&1 && return 0
        sleep 0.2
        n=$((n - 1))
    done
    return 1
}

check() { # check <description> <command...>
    what=$1; shift
    if "$@"; then echo "PASS  $what"; else echo "FAIL  $what"; failed=$((failed + 1)); fi
}

start_unit() { # start_unit <unit> [more driver options]
    u=$1; shift
    $LAUNCHER "$drv" -t vbus -u "$u" $CAN_GSUSB_ARGS "$@" </dev/null >/dev/null 2>&1 &
}

lines() { if [ -f "$1" ]; then wc -l <"$1" | tr -d ' '; else echo 0; fi; }
has() { grep -q "$2" "$1" 2>/dev/null; }
count_is() { [ "$(lines "$1")" = "$2" ]; }
stat_of() { canctl -u"$1",rx0 -s | awk -F: -v k="$2" '$1 == k { print $2 + 0 }'; }
both_up() { [ -e /dev/can0/rx0 ] && [ -e /dev/can1/rx0 ]; }
none_up() { [ ! -e /dev/can0 ] && [ ! -e /dev/can1 ] && [ -z "$(unit_pid 0)" ] && [ -z "$(unit_pid 1)" ]; }
stop_all() {
    for u in 0 1; do p=$(unit_pid $u); [ -n "$p" ] && kill -TERM "$p"; done
    wait_until 5 none_up
}

if [ -e /dev/can0 ] || [ -e /dev/can1 ]; then
    echo "/dev/can0 or /dev/can1 exists; stop the drivers first" >&2
    exit 2
fi

start_unit 0
start_unit 1
check "two drivers start on the virtual bus" wait_until 5 both_up
sleep 1

# One frame each way; the sender must not hear itself.
"$dir/qcandump" -n 1 /dev/can1/rx0 >$out.1 2>&1 </dev/null &
"$dir/qcandump" -n 1 /dev/can0/rx0 >$out.0 2>&1 </dev/null &
sleep 1
"$dir/qcansend" /dev/can0/tx1 123#C0FFEE
check "frame sent on can0 arrives on can1" wait_until 3 has $out.1 "123  \[3\]  C0 FF EE"
sleep 1
check "the sender does not receive its own frame" count_is $out.0 0
"$dir/qcansend" /dev/can1/tx1 18DAF110#0210
check "29-bit frame sent on can1 arrives on can0" wait_until 3 has $out.0 "18DAF110  \[2\]  02 10"

# 500 frames one millisecond apart: nothing may be lost.
"$dir/qcandump" -n 500 /dev/can1/rx0 >$out.1 2>&1 </dev/null &
sleep 1
"$dir/qcansend" -c 500 -i 1 /dev/can0/tx1 100#AA55
check "500 paced frames all arrive" wait_until 5 count_is $out.1 500

# 500 frames back to back overrun the 64-frame mailbox queue of a slow
# reader, as on a real bus. Every frame must be either read or counted.
before=$(stat_of 1 "RX queue overflow")
"$dir/qcandump" -n 500 /dev/can1/rx0 >$out.1 2>&1 </dev/null &
dumper=$!
sleep 1
"$dir/qcansend" -c 500 /dev/can0/tx1 100#AA55
sleep 2
kill $dumper 2>/dev/null
lost=$(($(stat_of 1 "RX queue overflow") - before))
check "500 back-to-back frames are read or counted as overflow ($(lines $out.1) read, $lost counted)" \
    test $(($(lines $out.1) + lost)) = 500

# A node that dies must not disturb the node that keeps sending.
"$dir/qcansend" -c 200 -i 5 /dev/can0/tx1 200#01 &
sender=$!
sleep 0.3
kill -9 "$(unit_pid 1)"
wait $sender
check "sender finishes although its peer was killed" test $? = 0
answers() { canctl -u0,rx0 -s >/dev/null 2>&1; }
check "the surviving driver still answers" answers

start_unit 1
wait_until 5 test -e /dev/can1/rx0
"$dir/qcandump" -n 1 /dev/can1/rx0 >$out.1 2>&1 </dev/null &
sleep 1
"$dir/qcansend" /dev/can0/tx1 7FF#99
check "traffic resumes when the peer is back" wait_until 3 has $out.1 "7FF  \[1\]  99"

# Arguments the transport must refuse.
$LAUNCHER "$drv" -t vbus -u 1 $CAN_GSUSB_ARGS >/dev/null 2>&1 </dev/null
check "a second driver on the same unit is refused" test $? != 0
$LAUNCHER "$drv" -t vbus -u 9 $CAN_GSUSB_ARGS >/dev/null 2>&1 </dev/null
check "a unit outside the bus is refused" test $? != 0

stop_all
check "both drivers stop on SIGTERM" none_up

# The same pair under the High Availability Manager.
if [ ! -e /proc/ham ]; then
    ham </dev/null >/dev/null 2>&1
    wait_until 5 test -e /proc/ham
fi
if [ -n "$LAUNCHER" ]; then
    start_unit 0 -H -P "$LAUNCHER"
    start_unit 1 -H -P "$LAUNCHER"
else
    start_unit 0 -H
    start_unit 1 -H
fi
check "two supervised drivers start" wait_until 5 test -e /proc/ham/can-gsusb-1/death/restart
wait_until 5 both_up
"$dir/qcandump" -n 1 /dev/can1/rx0 >$out.1 2>&1 </dev/null &
sleep 1
"$dir/qcansend" /dev/can0/tx1 455#01
check "frame between the supervised drivers" wait_until 3 has $out.1 "455  \[1\]  01"
# Unit 0 now holds a connection to unit 1. When unit 1 is killed and
# restarted while the bus is idle, the next frame from unit 0 must still
# reach the new instance.
old=$(unit_pid 1)
kill -9 "$old"
restarted() { p=$(unit_pid 1); [ -n "$p" ] && [ "$p" != "$old" ] && [ -e /dev/can1/rx0 ]; }
check "HAM restarts the killed node" wait_until 10 restarted
"$dir/qcandump" -n 1 /dev/can1/rx0 >$out.1 2>&1 </dev/null &
sleep 1
"$dir/qcansend" /dev/can0/tx1 456#AB
check "the first frame after the restart arrives" wait_until 3 has $out.1 "456  \[1\]  AB"
stop_all
check "both supervised drivers stop on SIGTERM" none_up

rm -f $out.0 $out.1
if [ $failed -eq 0 ]; then echo "all virtual bus checks passed"; else echo "$failed virtual bus check(s) failed"; fi
exit $failed
