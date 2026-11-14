# A QNX image with the CAN driver started at boot

This directory extends `mkqnximage`, the image builder that ships with QNX
SDP 8.0. It adds one option, `--can`, which puts the driver in the image and
starts it at boot under the High Availability Manager, in its own security
type when the image uses a security policy.

Nothing here is needed to use the driver on a system you already have; for
that, copy `can-gsusb` to the target and start it as the main
[README](../README.md) shows.

## Build and run

Requirements: QNX SDP 8.0 with the CAN utilities and High Availability
Framework packages, and a virtual machine `mkqnximage` supports (QEMU,
VirtualBox or VMware).

```sh
source ~/qnx800/qnxsdp-env.sh
cd can-gsusb
git submodule update --init                   # CANopenNode, for the CANopen demo
make install                                  # binaries into build/stage/
export QNX_STAGE_nto=$PWD/build/stage         # where mkqnximage looks for them

mkdir ~/can-vm && cd ~/can-vm
mkqnximage --extra-dirs=<path to>/can-gsusb/image --type=qemu --run
```

`--can` takes one of:

| Value | What is started at boot |
|---|---|
| `vbus` (default) | two drivers, `/dev/can0` and `/dev/can1`, on a virtual bus: what is sent on one is received on the other |
| `loopback` | one driver, `/dev/can0`; frames sent come back to the sender |
| `gsusb` | one driver, `/dev/can0`, for a gs_usb (candleLight) USB adapter |
| `no` | nothing |

After boot, log in and try it:

```sh
ls /dev/can0 /dev/can1 /proc/ham        # devices and the HAM entities
qcandump /dev/can1/rx0 &
qcansend /dev/can0/tx1 123#DEADBEEF     # printed by qcandump
slay -s KILL can-gsusb                  # kill both drivers ...
ls /dev/can0 /dev/can1                  # ... HAM has restarted them
canopen-demo                            # CANopen device and gateway on the two interfaces
```

The mailboxes belong to the group `can` (mode 0660); `qnxuser` is a member.

After changing files in this directory, rebuild with `--clean`.

## What the option adds to the image

- the driver, `qcandump`, `qcansend`, `canopen-node`, `canopen-demo`,
  `canctl`, `ham` and `hamctrl` in `/system/bin`;
- two lines in the post-start script: `ham`, then the driver with `-H`
  (supervision) and `-U 77:77` (drop root);
- with `--secpol`, the same commands through `on -T ham_t` and
  `on -T can_gsusb_t`, the launcher for HAM restarts (`-P`), and the
  interrupt number the policy names (`-I 23` on x86_64);
- the group `can` (gid 77).
