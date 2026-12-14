# can-gsusb

A QNX 8.0 CAN driver for USB-CAN adapters that speak the gs_usb protocol
(candleLight, CANable with candleLight firmware and compatibles), built on the
QNX CAN Driver Development Kit (`libcan`).

It gives any QNX 8.0 target with a USB host port a CAN interface under
`/dev/can<unit>/`, usable with the standard `canctl` utility and the
`CAN_DEVCTL_*` API, without a HAT or an SPI controller.

> **Status: works with real adapters; still in development.** On a
> Raspberry Pi 5 (aarch64le) with two candleLight adapters wired to each
> other, the image of [`image/rpi5`](image/rpi5) boots and starts one driver
> for each adapter, as a non-root user and under the High Availability
> Manager. Frames cross the bus in both directions (11-bit, 29-bit, empty),
> the CANopen demonstration runs over it, and a killed driver is restarted
> and has its adapter working again.
> Without hardware, the same driver runs on the loopback and virtual bus
> transports, on the Pi and on x86_64, where it also runs under an enforced
> security policy. The USB transport is also tested against a simulated USB
> stack and simulated adapters on the build host.
> An adapter can be unplugged and plugged back in while frames flow.
> Not done yet: USB under the enforced security policy. See
> [Open points](#open-points).

To try it without hardware, [`image/`](image/README.md) builds a QNX virtual
machine image with two drivers on a virtual bus, optionally with a security
policy enforced. For a Raspberry Pi 5 with adapters, see
[`image/rpi5`](image/rpi5/README.md).

## How it works

```
 canctl / client app
        │  open, read, write, devctl
        ▼
 /dev/can0/rx0, tx0 ...        resource manager, owned by libcan (CAN DDK)
        │  transmit(), devctl(), event_handler() callbacks
        ▼
 core.c                        mailboxes, MID filters, statistics
        │  transport interface
        ├── transport_gsusb.c     gs_usb over libusbdi → io-usb-otg → adapter
        ├── transport_vbus.c      no hardware: a virtual bus between drivers
        └── transport_loopback.c  no hardware: sent frames are received back
```

- **QNX-specific pieces:** the `libcan` resource manager, native pulses to hand
  work from the USB threads to the resource-manager thread, `libusbdi` as a
  client of `io-usb-otg`, `slog2` logging, security-policy type transition and
  dropping root after start-up.
- **Loopback and virtual bus transports:** run the whole driver on a virtual
  machine with no adapter attached, so the resource manager and client API
  can be exercised anywhere. The virtual bus joins several driver processes
  with QNX message passing.

## Build

Requirements:

- QNX SDP 8.0 on a Linux host, with the package
  `com.qnx.qnx800.target.connectivity.can` (QNX SDP 8.0 Connectivity - CAN).
- Toolchain: `qcc` from the SDP (`gcc_ntox86_64`, `gcc_ntoaarch64le`).

```sh
source ~/qnx800/qnxsdp-env.sh
make                # build/x86_64/can-gsusb and build/aarch64le/can-gsusb
make test           # host tests, no SDP needed
```

`make test` runs two sets of tests on the build host: unit tests of the
hardware-independent parts (bit timing, wire format, frame queue), and tests
of the USB transport against a simulated USB stack with simulated adapters
([`tests/fake_usb`](tests/fake_usb)), under the address and thread
sanitizers. The second set checks the driver's own logic (start-up sequence,
flow control, unplugging and plugging in under load, choice between two
adapters, clean-up); it cannot show that a real adapter or the real USB stack
behaves like the simulation.

## Run

Targets: QNX 8.0 on x86_64 (virtual machine with USB passthrough) or aarch64le
(Raspberry Pi 5).

Without hardware:

```sh
can-gsusb -t loopback -u 0 -f -v &
canctl -u0,tx1 -w 0x48C0000,0,hello   # send standard id 0x123 (MID = id << 18)
canctl -u0,rx0 -r                     # it comes back on rx0
canctl -u0,rx0 -s                     # statistics
canctl -u0,rx0 -i                     # bit timing and mode
```

Two interfaces wired to each other, still without hardware: every driver
started with `-t vbus` is a node on one virtual bus, built on QNX message
passing between the driver processes. A frame sent through one unit is
received by the others and not by the sender, as on a real bus:

```sh
can-gsusb -t vbus -u 0 &
can-gsusb -t vbus -u 1 &
qcandump /dev/can1/rx0 &
qcansend /dev/can0/tx1 123#DEADBEEF   # shows up on can1
```

Mailboxes are numbered in one sequence, receive first: in raw mode the
devices are `rx0` and `tx1`; with `-m io -r 2 -x 1` they are `rx0`, `rx1`
and `tx2`. `canctl` appends a terminating NUL to the data string, so a
string of up to seven characters fits in one classic CAN frame.

MIDs follow the `canctl` convention: an 11-bit identifier sits in bits 18..28
of the MID, a 29-bit identifier in bits 0..28.

With an adapter (the USB stack `io-usb-otg` must be running):

```sh
can-gsusb -p                             # list the adapters plugged in, and exit
can-gsusb -u 0 -b 500000 -U 100:100 &
```

`-p` prints each gs_usb adapter with its USB serial number, channel count,
CAN clock and features, followed by the other USB devices the stack reports.
An adapter that only shows up among the other devices does not answer as a
gs_usb device: it may run different firmware (for example slcan, which
presents a serial port), or have a USB id the driver does not know, in which
case `-d vid:pid` makes the driver try it.

One driver process serves one adapter. With two adapters of the same kind,
start one driver for each and tell them apart by serial number:

```sh
can-gsusb -u 0 -S <serial of the first>  -U 100:100 &
can-gsusb -u 1 -S <serial of the second> -U 100:100 &
```

The adapter may be plugged in after the driver has started, and unplugged
and plugged in again while it runs; the devices under `/dev/can<unit>/`
stay, and frames sent meanwhile are refused.

Run `can-gsusb -h` for all options (bit rate, sample point, raw or I/O
mailbox mode, listen-only, adapter selection by `vid:pid` or serial number).

## Example clients

Two small programs show how an application uses the driver through the
standard QNX CAN client interface (`sys/can_dcmd.h`). They link no driver
code, so they work with other QNX CAN drivers that offer raw mailboxes.

```sh
qcandump &                    # blocks in the driver until frames arrive
qcansend 123#DEADBEEF         # 11-bit id 0x123, four data bytes
qcansend 18DAF110#0210        # 29-bit id
qcansend -c 100 -i 10 123#00  # 100 frames, 10 ms apart
```

```
   899.151252       123  [4]  DE AD BE EF
   899.156789  18DAF110  [2]  02 10
```

## CANopen on top of the driver

[`demo/canopen`](demo/canopen) runs the CANopenNode protocol stack on the
driver: a CANopen device on one interface, and on the other a gateway that
takes CiA 309-3 commands (NMT master, SDO client). `demo.sh` plays an
exchange between the two on the virtual bus and checks the result.

```sh
git submodule update --init && make demo
canopen-node -u 1 -i 10 &                        # device, node 10, on can1
echo "[1] 10 w 0x1017 0 u16 500" | canopen-node -u 0 -i 1 -g
```

## Layout

| Path | Contents |
|---|---|
| `src/core.c` | `libcan` callbacks, event delivery, devctls, privilege drop |
| `src/transport_gsusb.c` | gs_usb adapter over `libusbdi` |
| `src/transport_loopback.c` | virtual controller in loopback |
| `src/transport_vbus.c` | virtual bus between driver instances |
| `src/gsusb_proto.c` | gs_usb wire format (host-testable) |
| `src/bittiming.c` | bit-timing calculation (host-testable) |
| `src/frame_ring.c` | frame queue between threads (host-testable) |
| `src/mid.h` | CAN identifier ↔ QNX MID conversion |
| `src/ha.c` | supervision by the High Availability Manager |
| `src/can-gsusb.use` | usage text, printed by `-h` and by `use can-gsusb` |
| `policy/can_gsusb.secpol` | security policy rules for the driver |
| `policy/can_gsusb_ham.secpol` | additional rules for supervision by `ham` |
| `policy/can_gsusb_vbus.secpol` | additional rules for the virtual bus |
| `tools/qcandump.c`, `tools/qcansend.c` | example clients |
| `tests/test_main.c` | host unit tests |
| `tests/test_transport.c`, `tests/fake_usb/` | host tests of the USB transport against a simulated USB stack and adapters |
| `tests/target/` | tests that run on a QNX target |
| `demo/canopen/` | CANopenNode on the driver: QNX driver layer, node, scripted demo |
| `image/` | `mkqnximage` extension: driver in the image, started at boot; system policy for secure mode |
| `image/rpi5/` | boot image for the Raspberry Pi 5: the QNX BSP image plus the driver |

## Running under a security policy

[`policy/can_gsusb.secpol`](policy/can_gsusb.secpol) holds the rules for a
QNX security policy. With them the driver is started as

```sh
on -T can_gsusb_t can-gsusb -u 0 -I 23 -U 77:77
```

- **Start-up type `can_gsusb_t`:** may attach `/dev/can0/*`, create its
  channel, use one interrupt number to register the event pulse, and switch
  to uid/gid 77.
- **Run-time type `can_gsusb_t__run`:** has no rules. `libcan` moves the
  process into it when the resource manager starts, and the driver has
  already dropped root by then, so while it serves clients it holds no
  privileged abilities.

Checked on the x86_64 VM with the policy enforced: the driver starts, ends
up in `can_gsusb_t__run` as uid 77 and passes frames; asking for another
unit (`-u 5`), another user (`-U 55:55`) or another interrupt (`-I 24`) is
refused by the kernel and the driver exits with the error.

Two more files extend these rules:
[`policy/can_gsusb_ham.secpol`](policy/can_gsusb_ham.secpol) for supervision
by HAM and [`policy/can_gsusb_vbus.secpol`](policy/can_gsusb_vbus.secpol) for
the virtual bus, where the run-time type gets its only rule: it may connect
to other can-gsusb drivers. The rules the USB transport needs are not in
these files yet; [Open points](#open-points) says what they are.

[`image/`](image/README.md) builds a complete QNX image that starts the
driver at boot, and includes a full system policy with which that image runs
in secure mode.

## Automatic restart with the High Availability Manager

With `-H` the driver places itself under the supervision of the QNX High
Availability Manager (`ham` must be running):

```sh
ham
can-gsusb -u 0 -b 500000 -U 100:100 -H
```

- **The process dies**, for whatever reason: HAM starts it again with the
  same command line.
- **The process is alive but no longer serves clients:** a heartbeat thread
  sends the resource-manager thread the same pulse that frame delivery uses
  and reports a heartbeat to HAM only if that pulse was handled. When the
  heartbeats stop, HAM kills the process, and the rule above restarts it.
  This catches a blocked resource-manager thread, not only a dead process.
- **The driver is stopped on purpose** (SIGTERM): it leaves supervision
  before doing anything else and is not restarted.

`-P` puts words in front of the restart command, starting with a full path
because HAM does not search `PATH`. Under a security policy the restarted
driver has to enter its type again:

```sh
on -T can_gsusb_t can-gsusb -u 0 -I 23 -U 77:77 -H -P "/proc/boot/on -T can_gsusb_t"
```

The security policy rules for this are in
[`policy/can_gsusb_ham.secpol`](policy/can_gsusb_ham.secpol), which also
holds example rules for `ham` itself. The driver only needs to reach `ham`
while it starts; its run-time type still has no rules.

The driver registers with HAM as the last step of start-up, so a driver that
cannot start (wrong option, unit already in use) is reported once instead of
being restarted in a loop. The other side of that choice: if a *restarted*
instance fails during its own start-up, it is not started a third time.

[`tests/target/test_ham.sh`](tests/target/test_ham.sh) runs these cases on a
target with the loopback transport: SIGKILL, SIGSTOP, a held
resource-manager thread, an idle driver, SIGTERM, and SIGTERM after the
driver's stderr has gone away. All of them pass on the x86_64 VM, both
without a security policy and with a policy enforced (`ham` in `ham_t`, the
driver in `can_gsusb_t`).

## Event delivery without an interrupt

`libcan` runs a driver's `event_handler()` when a pulse with a registered
code arrives on its channel, and the only registration call the CAN DDK
offers, `can_resmgr_attach_intr()`, also attaches a hardware interrupt. A USB
adapter has none. At start-up the driver therefore:

1. finds `libcan`'s channel, as the one channel the process gains across
   `can_resmgr_init()` (`DCMD_PROC_CHANNELS` on `/proc/self/as`);
2. connects to that channel so that the USB threads can send it a pulse;
3. registers its pulse code through `can_resmgr_attach_intr()` and
   immediately detaches the interrupt again with `InterruptDetach()`, so no
   interrupt stays attached while the driver runs.

The interrupt number used in step 3 is chosen automatically (the highest one
the kernel accepts) or set with `-I`. This relies on `libcan` keeping the
pulse registration after the interrupt is detached, which holds on SDP 8.0
but is not a documented guarantee. Two alternatives were tried and do not
work on QNX 8.0: `_NTO_INTR_SPARE` is rejected by the kernel, and a resource
manager cannot open its own device to obtain a connection.

## Open points

Seen to work on QNX 8.0, on a Raspberry Pi 5 (USB stack `io-usb-otg` with
the `dwc3-xhci` driver) with two candleLight adapters (1d50:606f, firmware
version 2, 48 MHz CAN clock) wired to each other at 500 kbit/s:

- the adapters answer the gs_usb requests; `can-gsusb -p` prints what they
  report;
- frames go out and come in over the bulk endpoints, between the two
  adapters and with one adapter alone in controller loopback (`-L`); every
  one of 1000 frames sent in a row from one adapter arrived at the other;
- two drivers, each given its adapter by serial number (`-S`), run side by
  side. An adapter in use cannot be attached by a second program: the other
  driver, and `-p`, report it as in use and leave it alone;
- the drivers start at boot, drop to a non-root user, and are restarted by
  the High Availability Manager after `kill -9`, with the adapter working
  again;
- the CANopen demonstration (`CANOPEN_LISTEN=none`) passes over the wire;
- an adapter is pulled out and plugged back in, idle and with frames
  flowing both ways: the driver reports the removal, the other driver is
  not disturbed, and the adapter is configured again and carries traffic as
  soon as it is back. On this stack the failed transfers are reported
  first and the removal after them. While its adapter is away a driver
  drops the frames written to it (counted, and logged once); the driver at
  the other end of the wire, whose frames nobody acknowledges, reports
  `EAGAIN` once its transmit slots are full.

One thing the adapters did that the simulation did not: after a driver has
used an adapter and stopped, the first control request of the next driver
is not answered (it times out; the following ones are answered). The driver
now sends the one optional request first, with a short timeout, and repeats
the first required one. The simulated adapters can do the same.

Earlier, on an x86_64 virtual machine with USB devices that are not
adapters (selected with `-d`), the same code was seen to connect to the USB
stack, attach, read descriptors, be refused cleanly, and handle a device
plugged in again long after root was dropped.

Still open:

1. **URBs the stack keeps.** The driver never reuses an URB before the USB
   stack has returned it, and replaces one the stack keeps after an unplug.
   Whether the real stack ever keeps one was not observed; the simulation
   covers both cases.
2. **USB under the security policy.** All USB memory is allocated at
   start-up, before root is dropped. On the virtual machine, with the policy
   generator, the start-up type needed one more ability (`channel_connect`
   to the USB stack's type) and the run-time type none; and the USB stack
   reads its clients' memory, so its own type needs `xprocess_mem_read` for
   the driver's user id. The policy files do not have the USB rules yet, and
   the Raspberry Pi image runs without a security policy.
3. **CAN error states.** What the driver reports when the bus is
   disconnected or shorted (error frames, bus-off) has not been exercised
   with hardware.

## License

Apache-2.0. See [LICENSE](LICENSE).

The gs_usb protocol implementation was written from the protocol's public
definition; no code from other gs_usb drivers is included.
