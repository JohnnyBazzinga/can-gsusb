#!/bin/sh
# Copyright 2026 can-gsusb contributors
# SPDX-License-Identifier: Apache-2.0
#
# Builds a boot image for the Raspberry Pi 5 that is the image of the QNX
# board support package (BSP) plus the CAN driver, started at boot under the
# High Availability Manager.
#
#   mkifs-rpi5.sh <BSP directory> [output file]
#
# <BSP directory> is the unpacked and built QNX SDP 8.0 BSP for the
# Raspberry Pi 5 (the one that holds images/rpi5.build; run `make` in it
# once). The output defaults to ifs-rpi5.bin in the current directory; copy
# it to the boot partition of the SD card in place of the BSP's own image.
#
# Needs the QNX SDP 8.0 environment (source qnxsdp-env.sh) and the driver
# built and staged with `make install` in the top directory.
#
# Environment:
#   CAN_SERIALS   USB serial numbers of the adapters, separated by commas:
#                 the first becomes /dev/can0, the second /dev/can1, ...
#                 (`can-gsusb -p` on the target lists them). Without it, one
#                 driver is started for each adapter that is plugged in at
#                 boot, in the order the USB stack reports them.
#   CAN_BITRATE   bus bit rate in bit/s (default 500000)
#   SSH_KEYS      a file of SSH public keys that may log in as root (the
#                 image's sshd refuses root logins by password)
#   UART4_CONSOLE yes: also start the BSP's console on the 40-pin header
#                 (pin 32 transmits, pin 33 receives, 115200 baud), a root
#                 shell without a login, and print the network address
#                 there. For when nothing is plugged into the debug UART.
#
# The BSP's build file is not changed: a copy gets the group `can`, the
# files below, and a /scripts/board_startup.sh, which the BSP's start-up
# already runs if it exists.

set -e

usage() { echo "usage: mkifs-rpi5.sh <BSP directory> [output file]" >&2; exit 2; }
fail() { echo "mkifs-rpi5.sh: $*" >&2; exit 1; }

[ $# -ge 1 ] && [ $# -le 2 ] || usage
bsp=$(cd "$1" 2>/dev/null && pwd) || fail "no such directory: $1"
out=${2:-ifs-rpi5.bin}
case "$out" in /*) ;; *) out=$(pwd)/$out;; esac

here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../.." && pwd)
stage=$repo/build/stage/aarch64le/usr/bin
bitrate=${CAN_BITRATE:-500000}
uid=77 # user and group the driver runs as; the group is created as "can"

[ -n "$QNX_TARGET" ] || fail "QNX_TARGET is not set: source qnxsdp-env.sh first"
[ -f "$bsp/images/rpi5.build" ] || fail "$bsp/images/rpi5.build not found: is this the Raspberry Pi 5 BSP?"
[ -d "$bsp/install/aarch64le" ] || fail "$bsp/install is empty: run 'make' in the BSP directory first"
for f in can-gsusb qcandump qcansend canopen-node canopen-demo.sh; do
    [ -f "$stage/$f" ] || fail "$stage/$f not found: run 'make install' in $repo"
done
[ -f "$QNX_TARGET/aarch64le/usr/sbin/ham" ] || fail "ham not found: install the QNX SDP High Availability Framework package"
[ -f "$QNX_TARGET/aarch64le/bin/canctl" ] || fail "canctl not found: install the QNX SDP CAN package"
case "$CAN_SERIALS" in *[!A-Za-z0-9,._-]*) fail "CAN_SERIALS may hold letters, digits, '.', '_', '-' and commas";; esac
case "$bitrate" in ''|*[!0-9]*) fail "CAN_BITRATE must be a number";; esac
case "${UART4_CONSOLE:-no}" in yes|no) ;; *) fail "UART4_CONSOLE must be yes or no";; esac
keys=
if [ -n "$SSH_KEYS" ]; then
    [ -f "$SSH_KEYS" ] || fail "SSH_KEYS: no such file: $SSH_KEYS"
    case "$SSH_KEYS" in /*) keys=$SSH_KEYS;; *) keys=$(pwd)/$SSH_KEYS;; esac
fi
grep -q '^qnxuser:x:1000$' "$bsp/images/rpi5.build" || fail "the BSP's /etc/group is not as expected; cannot add the group 'can'"

# Lines for the start-up script when the console on the header is wanted.
# A backslash is written twice: mkifs takes one away.
console_start=
console_report=
if [ "${UART4_CONSOLE:-no}" = yes ]; then
    grep -q '^uart4_console.sh = ' "$bsp/images/rpi5.build" || fail "the BSP has no uart4_console.sh; cannot honour UART4_CONSOLE"
    console_start='
# A root shell on the 40-pin header: pin 32 transmits, pin 33 receives.
ksh /proc/boot/uart4_console.sh >/dev/null 2>&1 &
waitfor /dev/ser4 5
'
    console_report='
# Tell that console which address DHCP gave, once there is one.
(
    n=0
    while [ $n -lt 30 ]; do
        addr=$(ifconfig cgem0 2>/dev/null | sed -n "s/^.*inet \\([0-9.]*\\) netmask.*/\\1/p")
        [ -n "$addr" ] && break
        sleep 1
        n=$((n + 1))
    done
    [ -n "$addr" ] || addr="none yet"
    echo "can-gsusb image: network address $addr; CAN devices:" /dev/can* >/dev/ser4
) &
'
fi

work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
build=$work/rpi5-can.build

# The group `can`, with qnxuser as a member, goes into the BSP's /etc/group.
sed "s/^qnxuser:x:1000\$/qnxuser:x:1000\\
can:x:$uid:qnxuser/" "$bsp/images/rpi5.build" >"$build"

cat >>"$build" <<EOF


################################################################################################
## can-gsusb: CAN driver for gs_usb USB adapters, High Availability Manager, tools
## (added by mkifs-rpi5.sh)
################################################################################################
[uid=0 gid=0 perms=0755] /usr/bin/can-gsusb=$stage/can-gsusb
[uid=0 gid=0 perms=0755] /usr/bin/qcandump=$stage/qcandump
[uid=0 gid=0 perms=0755] /usr/bin/qcansend=$stage/qcansend
[uid=0 gid=0 perms=0755] /usr/bin/canopen-node=$stage/canopen-node
[uid=0 gid=0 perms=0755] /usr/bin/canopen-demo.sh=$stage/canopen-demo.sh
[uid=0 gid=0 perms=0755] /usr/bin/canctl=canctl
[uid=0 gid=0 perms=0755] /usr/sbin/ham=ham
[uid=0 gid=0 perms=0755] /usr/sbin/hamctrl=hamctrl
/usr/lib/libham.so=libham.so
## for the scripts in tests/target
[uid=0 gid=0 perms=0755] /usr/bin/gawk=gawk
[type=link] /usr/bin/awk=/usr/bin/gawk
[uid=0 gid=0 perms=0755] /usr/bin/tr=tr

[uid=0 gid=0 perms=0644] /etc/can-gsusb.serials = {
$(echo "$CAN_SERIALS" | tr ',' '\n')
}

[uid=0 gid=0 perms=0755] /scripts/board_startup.sh = {
#!/bin/ksh
# Run by the BSP's start-up, after the USB stack. Starts the High Availability
# Manager and one CAN driver for each adapter; each driver drops to uid $uid
# and is restarted by HAM if it dies or stops responding.
$console_start
echo "Starting the High Availability Manager and the CAN driver ..."
ham
waitfor /proc/ham 5

serials=\$(cat /etc/can-gsusb.serials)
if [ -z "\$serials" ]; then
    # The adapters plugged in now, in the order the USB stack reports them.
    serials=\$(can-gsusb -p | sed -n 's/^[0-9a-f:]*  serial \\\\([^ ()]*\\\\)  (bus.*/\\\\1/p')
fi

unit=0
for serial in \$serials; do
    can-gsusb -u \$unit -S \$serial -b $bitrate -U $uid:$uid -H
    unit=\$((unit + 1))
done
if [ \$unit -eq 0 ]; then
    # No adapter with a serial number yet: /dev/can0 serves the first one plugged in.
    can-gsusb -u 0 -b $bitrate -U $uid:$uid -H
fi
$console_report}
EOF

if [ -n "$keys" ]; then
    cat >>"$build" <<EOF

[uid=0 gid=0 type=dir dperms=0700] /root/.ssh
[uid=0 gid=0 perms=0600] /root/.ssh/authorized_keys=$keys
EOF
fi

# The BSP's build file names some files relative to its images directory.
(cd "$bsp/images" && mkifs -r ../install "$build" "$out")
echo "built $out"
