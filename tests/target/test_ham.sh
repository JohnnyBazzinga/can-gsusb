#!/bin/sh
# Copyright 2026 can-gsusb contributors
# SPDX-License-Identifier: Apache-2.0
#
# Target test: supervision of can-gsusb by the High Availability Manager.
# Runs on QNX 8.0 as root, needs no CAN hardware (loopback transport).
#
#   test_ham.sh [dir]
#
# dir holds can-gsusb, qcandump, qcansend and holdthread (default: the
# directory of this script). CAN unit 0 must be free. ham is started if it
# is not running yet, and left running.
#
# Environment:
#   CAN_GSUSB_ARGS   extra driver options, e.g. "-I 23 -U 77:77"
#   LAUNCHER         words to start the driver with, with a full path, e.g.
#                    "/proc/boot/on -T can_gsusb_t"; also passed to the
#                    driver as its restart prefix (-P)

dir=${1:-$(dirname "$0")}
drv=$dir/can-gsusb
dev=/dev/can0
failed=0

drv_pid() { pidin -f an | awk '$2 ~ /can-gsusb$/ { print $1; exit }'; }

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

new_instance() { p=$(drv_pid); [ -n "$p" ] && [ "$p" != "$1" ] && [ -e $dev/rx0 ]; }
no_instance()  { [ -z "$(drv_pid)" ] && [ ! -e $dev/rx0 ] && [ ! -e /proc/ham/can-gsusb-0 ]; }

check() { # check <description> <command...>
    what=$1; shift
    if "$@"; then echo "PASS  $what"; else echo "FAIL  $what"; failed=$((failed + 1)); fi
}

round_trip() {
    rm -f /tmp/test_ham.dump
    "$dir/qcandump" -n 1 >/tmp/test_ham.dump 2>&1 </dev/null &
    sleep 1
    "$dir/qcansend" 123#C0FFEE >/dev/null 2>&1
    wait_until 3 grep -q "C0 FF EE" /tmp/test_ham.dump
}

start_driver() { # start_driver <stderr destination command>
    if [ -n "$LAUNCHER" ]; then
        $LAUNCHER "$drv" -t loopback -u 0 $CAN_GSUSB_ARGS -H -P "$LAUNCHER" "$@"
    else
        "$drv" -t loopback -u 0 $CAN_GSUSB_ARGS -H "$@"
    fi
}

if [ -n "$(drv_pid)" ] || [ -e $dev ]; then
    echo "can-gsusb is already running or $dev exists; stop it first" >&2
    exit 2
fi
if [ ! -e /proc/ham ]; then
    ham </dev/null >/dev/null 2>&1
    wait_until 5 test -e /proc/ham || { echo "cannot start ham" >&2; exit 2; }
fi

start_driver </dev/null >/dev/null 2>&1 &
check "driver starts and registers with HAM" wait_until 5 test -e /proc/ham/can-gsusb-0/death/restart
check "frame round trip" round_trip

old=$(drv_pid)
kill -9 "$old"
check "restarted after SIGKILL" wait_until 10 new_instance "$old"
check "frame round trip after restart" round_trip

old=$(drv_pid)
kill -STOP "$old"
check "restarted after the whole process stops (SIGSTOP)" wait_until 15 new_instance "$old"

old=$(drv_pid)
"$dir/holdthread" "$old" 1 hold
check "restarted after only the resource-manager thread blocks" wait_until 15 new_instance "$old"
check "frame round trip after restart" round_trip

old=$(drv_pid)
sleep 6
check "no restart while idle" test "$(drv_pid)" = "$old"

kill -TERM "$old"
check "SIGTERM stops the driver for good" wait_until 5 no_instance
sleep 2
check "still stopped two seconds later" no_instance

# A driver whose stderr has gone away must still stop cleanly: the reader
# of the pipe exits after start-up, so the next log line hits a closed pipe.
( start_driver -f </dev/null 2>&1 | sleep 2 ) &
wait_until 5 test -e /proc/ham/can-gsusb-0/death/restart
old=$(drv_pid)
sleep 3
check "still the same instance once its stderr is closed" test "$(drv_pid)" = "$old"
kill -TERM "$old"
check "SIGTERM with a closed stderr stops the driver for good" wait_until 5 no_instance
sleep 2
check "still stopped two seconds later" no_instance

rm -f /tmp/test_ham.dump
if [ $failed -eq 0 ]; then echo "all HAM checks passed"; else echo "$failed HAM check(s) failed"; fi
exit $failed
