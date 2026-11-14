# can-gsusb

A QNX 8.0 CAN driver for USB-CAN adapters that speak the gs_usb protocol
(candleLight, CANable with candleLight firmware and compatibles), built on the
QNX CAN Driver Development Kit (`libcan`).

It gives any QNX 8.0 target with a USB host port a CAN interface under
`/dev/can<unit>/`, usable with the standard `canctl` utility and the
`CAN_DEVCTL_*` API, without a HAT or an SPI controller.

> **Status: early development.** The code builds for x86_64 and aarch64le and
> the hardware-independent parts are unit-tested on the host. The driver has
> **not yet been run on a QNX target**. See [Open points](#open-points).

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
        └── transport_loopback.c  no hardware: sent frames are received back
```

- **QNX-specific pieces:** the `libcan` resource manager, native pulses to hand
  work from the USB threads to the resource-manager thread, `libusbdi` as a
  client of `io-usb-otg`, `slog2` logging, security-policy type transition and
  dropping root after start-up.
- **Loopback transport:** runs the whole driver on a virtual machine with no
  adapter attached, so the resource manager and client API can be exercised
  anywhere.

## Build

Requirements:

- QNX SDP 8.0 on a Linux host, with the package
  `com.qnx.qnx800.target.connectivity.can` (QNX SDP 8.0 Connectivity - CAN).
- Toolchain: `qcc` from the SDP (`gcc_ntox86_64`, `gcc_ntoaarch64le`).

```sh
source ~/qnx800/qnxsdp-env.sh
make                # build/x86_64/can-gsusb and build/aarch64le/can-gsusb
make test           # host unit tests, no SDP needed
```

## Run

Targets: QNX 8.0 on x86_64 (virtual machine with USB passthrough) or aarch64le
(Raspberry Pi 5).

Without hardware:

```sh
can-gsusb -t loopback -u 0 -f -v &
canctl -u0,tx0 -w 0x48C0000,0,hello   # send standard id 0x123 (MID = id << 18)
canctl -u0,rx0 -r                     # it comes back on rx0
canctl -u0,rx0 -s                     # statistics
```

MIDs follow the `canctl` convention: an 11-bit identifier sits in bits 18..28
of the MID, a 29-bit identifier in bits 0..28.

With an adapter (the USB stack `io-usb-otg` must be running):

```sh
can-gsusb -u 0 -b 500000 -U 100:100 &
```

Run `can-gsusb -h` for all options (bit rate, sample point, raw or I/O
mailbox mode, listen-only, adapter selection by `vid:pid`).

## Layout

| Path | Contents |
|---|---|
| `src/core.c` | `libcan` callbacks, event delivery, devctls, privilege drop |
| `src/transport_gsusb.c` | gs_usb adapter over `libusbdi` |
| `src/transport_loopback.c` | virtual controller |
| `src/gsusb_proto.c` | gs_usb wire format (host-testable) |
| `src/bittiming.c` | bit-timing calculation (host-testable) |
| `src/frame_ring.c` | frame queue between threads (host-testable) |
| `src/mid.h` | CAN identifier ↔ QNX MID conversion |
| `tests/test_main.c` | host unit tests |

## Open points

Things that compile but still have to be confirmed on a target:

1. **Event delivery.** `libcan` documents events only for hardware
   interrupts. The driver registers its pulse with
   `can_resmgr_attach_intr()` on `_NTO_INTR_SPARE` (an interrupt that never
   fires) and sends that pulse itself over a connection obtained by opening
   its own device.
2. **Control pipe.** `usbd_open_pipe()` is called with the device descriptor
   to open endpoint 0.
3. **USB hot-unplug.** URBs still in flight are released in the removal
   callback; the exact ordering the USB stack expects is untested.

## License

Apache-2.0. See [LICENSE](LICENSE).

The gs_usb protocol implementation was written from the protocol's public
definition; no code from other gs_usb drivers is included.
