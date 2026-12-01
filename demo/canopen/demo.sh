#!/bin/sh
# Copyright 2026 can-gsusb contributors
# SPDX-License-Identifier: Apache-2.0
#
# CANopen over can-gsusb, with or without hardware. Runs on QNX 8.0.
#
#   demo.sh [dir]
#
# dir holds canopen-node (default: the directory of this script); can-gsusb,
# qcandump and canctl must be in PATH or in dir. Needs two CAN units on one
# bus, /dev/can0 and /dev/can1. If they do not exist the script starts two
# can-gsusb drivers on the virtual bus and stops them at the end.
#
# Environment:
#   CANOPEN_LISTEN   unit of a third node that only listens, so that the
#                    traffic can be shown and checked (default 2, started on
#                    the virtual bus if it does not exist). "none" when
#                    /dev/can0 and /dev/can1 are two adapters on a real bus
#                    and there is no third one: the checks of the traffic
#                    are then skipped.
#   CAN_GSUSB_ARGS   extra options for the drivers the script starts
#   LAUNCHER         words to start them with, e.g. "/proc/boot/on -T
#                    can_gsusb_t" on a system with a security policy
#
# What happens:
#   - a CANopen device (node 10) runs on can1
#   - a gateway (node 1) runs on can0 and is given CiA 309-3 commands:
#     read the device type, set the heartbeat time to 200 ms, read it back,
#     put the device in pre-operational state
#   - a third node only listens, so the traffic can be shown
# The script checks the answers and the heartbeats and exits non-zero if
# something is not as expected.

dir=${1:-$(dirname "$0")}
PATH=$dir:$PATH
tmp=/tmp/canopen_demo.$$
failed=0
started=""
listen=${CANOPEN_LISTEN:-2}

check() { # check <description> <command...>
    what=$1; shift
    if "$@"; then echo "PASS  $what"; else echo "FAIL  $what"; failed=$((failed + 1)); fi
}
bus_check() { # like check, for what only the listening node can see
    if [ "$listen" = none ]; then echo "SKIP  $1 (no listening node)"; else check "$@"; fi
}
has() { grep -q "$2" "$1" 2>/dev/null; }
count() { grep -c "$2" "$1" 2>/dev/null; }
wait_for() { n=25; while [ $n -gt 0 ]; do [ -e "$1" ] && return 0; sleep 0.2; n=$((n - 1)); done; return 1; }

start_unit() {
    $LAUNCHER can-gsusb -t vbus -u "$1" $CAN_GSUSB_ARGS </dev/null >/dev/null 2>&1 &
    started="$started $!"
    wait_for /dev/can$1/rx0 || { echo "cannot start can-gsusb for unit $1" >&2; exit 2; }
}

if [ ! -e /dev/can0/rx0 ] && [ ! -e /dev/can1/rx0 ]; then
    echo "starting two can-gsusb drivers on the virtual bus"
    start_unit 0
    start_unit 1
fi
[ -e /dev/can0/rx0 ] && [ -e /dev/can1/rx0 ] || { echo "/dev/can0 and /dev/can1 are needed" >&2; exit 2; }
# A listener on a third unit shows the traffic.
dumper=
if [ "$listen" != none ]; then
    if [ ! -e /dev/can$listen/rx0 ]; then start_unit "$listen"; fi
    qcandump /dev/can$listen/rx0 </dev/null >$tmp.bus 2>&1 &
    dumper=$!
fi

canopen-node -u 1 -i 10 </dev/null >$tmp.dev 2>&1 &
device=$!
sleep 1

{
    sleep 1; echo "[1] 10 r 0x1000 0 u32"       # device type
    sleep 1; echo "[2] 10 r 0x1017 0 u16"       # heartbeat time: 0, no heartbeat
    sleep 1; echo "[3] 10 w 0x1017 0 u16 200"   # heartbeat every 200 ms
    sleep 2; echo "[4] 10 r 0x1017 0 u16"
    sleep 1; echo "[5] 10 preop"                # NMT: pre-operational
    sleep 2; echo "[6] 10 r 0x2000 0 u8"        # no such object: SDO abort
    sleep 1
} | canopen-node -u 0 -i 1 -g >$tmp.gw 2>$tmp.gwerr

kill $device $dumper 2>/dev/null
sleep 1

echo "--- gateway (node 1 on can0) answers"
cat $tmp.gw
if [ "$listen" != none ]; then
    echo "--- bus traffic seen by a third node (first 24 frames)"
    head -24 $tmp.bus
fi
echo "---"

bus_check "device boot-up message (70A#00)"                  has $tmp.bus " 70A  \[1\]  00"
check "SDO read of the device type answered"             has $tmp.gw "^\[1\] 0"
check "heartbeat time is 0 at start"                     has $tmp.gw "^\[2\] 0"
check "SDO write of the heartbeat time accepted"         has $tmp.gw "^\[3\] OK"
check "heartbeat time reads back as 200"                 has $tmp.gw "^\[4\] 200"
bus_check "operational heartbeats on the bus (70A#05)"       test "$(count $tmp.bus ' 70A  \[1\]  05')" -ge 10
check "NMT command accepted"                             has $tmp.gw "^\[5\] OK"
bus_check "NMT frame on the bus (000#800A)"                  has $tmp.bus " 000  \[2\]  80 0A"
bus_check "pre-operational heartbeats on the bus (70A#7F)"   test "$(count $tmp.bus ' 70A  \[1\]  7F')" -ge 5
check "read of a missing object is aborted"              has $tmp.gw "^\[6\] ERROR:0x06020000"

for p in $started; do kill -TERM $p 2>/dev/null; done
rm -f $tmp.bus $tmp.dev $tmp.gw $tmp.gwerr
if [ $failed -eq 0 ]; then echo "CANopen demonstration passed"; else echo "$failed check(s) failed"; fi
exit $failed
