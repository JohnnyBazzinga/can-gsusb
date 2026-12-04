# The driver on a Raspberry Pi 5

`mkifs-rpi5.sh` builds a boot image for the Raspberry Pi 5: the image of the
QNX board support package (BSP) with the CAN driver added and started at
boot under the High Availability Manager.

> **Status: works on the board.** On a Raspberry Pi 5 with two candleLight
> adapters the image boots from an SD card prepared as below, gets an
> address by DHCP, accepts SSH logins, and starts the High Availability
> Manager and one driver for each adapter as a non-root user; frames cross
> the wire between `/dev/can0` and `/dev/can1`. The tests in
> [`tests/target`](../../tests/target) pass on the board over the virtual
> bus.

## Build the image

Requirements: QNX SDP 8.0 with the CAN and High Availability Framework
packages, and the BSP "QNX SDP 8.0 BSP for Raspberry Pi 5 (BCM2712)" from the
QNX Software Center.

```sh
source ~/qnx800/qnxsdp-env.sh
unzip BSP_raspberrypi-bcm2712-rpi5_*.zip -d ~/bsp-rpi5 && make -C ~/bsp-rpi5

cd can-gsusb
git submodule update --init && make install
image/rpi5/mkifs-rpi5.sh ~/bsp-rpi5            # writes ifs-rpi5.bin
```

Settings, as environment variables:

| Variable | Meaning |
|---|---|
| `CAN_SERIALS` | USB serial numbers of the adapters, separated by commas: the first becomes `/dev/can0`, the second `/dev/can1`. Without it, one driver is started for each adapter plugged in at boot, in the order the USB stack reports them. |
| `CAN_BITRATE` | bus bit rate in bit/s (default 500000) |
| `SSH_KEYS` | file of SSH public keys that may log in as root; the image's `sshd` refuses root logins by password |
| `UART4_CONSOLE` | `yes`: a second console on the 40-pin header, for when nothing is plugged into the debug UART (see below) |

The script does not change the BSP. It builds from a copy of the BSP's build
file with three additions: the group `can` (with `qnxuser` as a member), the
files listed below, and `/scripts/board_startup.sh`, which the BSP's start-up
runs if it exists.

Added to the image: `can-gsusb`, `qcandump`, `qcansend`, `canopen-node`,
`canopen-demo.sh`, `canctl`, `ham`, `hamctrl`, and `awk` and `tr` for the
scripts in [`tests/target`](../../tests/target).

## SD card and console

From the QNX guide for this BSP
([Transfer the image](https://www.qnx.com/developers/docs/BSP8.0/com.qnx.doc.bsp_raspberrypi.bcm2712.rpi5_8.0/topic/bsp_transfer.html),
[Hardware](https://www.qnx.com/developers/docs/BSP8.0/com.qnx.doc.bsp_raspberrypi.bcm2712.rpi5_8.0/topic/bsp_hw.html)):

1. Write Raspberry Pi OS (64-bit) to the card with Raspberry Pi Imager. Only
   its boot partition (`bootfs`, FAT32) is used; it already holds the
   firmware files the board needs (`bcm2712-rpi-5-b.dtb`,
   `bcm2712d0-rpi-5-b.dtb`, `overlays/`).
2. Copy `ifs-rpi5.bin` to that partition.
3. Replace the contents of `config.txt` on that partition with:

   ```
   [all]
   enable_uart=1
   force_turbo=1
   kernel=ifs-rpi5.bin
   ```

4. The console is the board's UART connector (the three-pin socket a
   Raspberry Pi Debug Probe plugs into), 115200 baud, 8 data bits, no
   parity, one stop bit, no flow control. It gives a root shell without a
   login.

With `UART4_CONSOLE=yes` the image also starts the BSP's console on the
40-pin header: pin 32 transmits, pin 33 receives, pin 34 is ground, same
serial settings. It is a root shell without a login as well, it appears
after start-up (the boot messages only go to the debug UART), and the
image prints its network address there once DHCP has given one.

The image asks for a network address by DHCP on the Ethernet port and starts
`sshd`. Accounts: `root` / `root` and `qnxuser` / `qnxuser`; over SSH, log in
as `qnxuser` (and use `su`), or as root with a key given in `SSH_KEYS`.

To replace the image later without taking the card out, on the board:

```sh
mount -t dos /dev/sd0t12 /mnt/boot    # the card's boot partition
cp /tmp/ifs-rpi5.bin /mnt/boot/ifs-rpi5.bin && umount /mnt/boot && shutdown
```

## After boot

```sh
ifconfig cgem0                    # on the console: the address DHCP gave
can-gsusb -p                      # the adapters and their serial numbers
ls /dev/can0 /dev/can1 /proc/ham  # devices and the HAM entities
```

With two adapters wired to each other (CAN-H to CAN-H, CAN-L to CAN-L, a
120 ohm resistor at each end):

```sh
qcandump /dev/can1/rx0 &
qcansend /dev/can0/tx1 123#DEADBEEF
```
