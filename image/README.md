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
| `gsusb:<serial>,<serial>` | one driver for each USB serial number given, `/dev/can0`, `/dev/can1`, ...; `can-gsusb -p` on the target lists the serial numbers |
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

## With the security policy enforced

`--secpol=secure` builds an image that loads a security policy at boot and
enforces it; `--policy` names the policy. A complete policy for the x86_64
VirtualBox image is in [`policy/vbox-x86_64.secpol`](policy/vbox-x86_64.secpol):

```sh
mkqnximage --extra-dirs=<path to>/can-gsusb/image --type=vbox --arch=x86_64 \
           --secpol=secure --policy=<path to>/can-gsusb/image/policy/vbox-x86_64.secpol
```

On that image:

- the drivers run as uid 77 in the type `can_gsusb_t__run`, whose only rule
  lets them reach the other drivers on the virtual bus; HAM runs in `ham_t`;
- `canopen-demo` and the tests in [`tests/target`](../tests/target) pass
  (`test_ham.sh` and `test_vbus.sh`, started with
  `LAUNCHER="/proc/boot/on -T can_gsusb_t" CAN_GSUSB_ARGS="-I 23 -U 77:77"`);
- `qnxuser`, a member of the group `can`, can send and receive frames but
  can neither signal the driver nor start one;
- a driver started for a unit or a user the policy does not name is refused
  (`-u 5`, `-U 55:55`), and so is one started from a root login without
  `on -T can_gsusb_t`;
- `pidin -f a_n` shows the security type of every process.

A system policy describes one particular image, so for another machine or
virtual machine type it has to be generated there. That is the usual QNX
procedure, and the driver needs nothing special for it:

1. build the image with `--secpol=open`, boot it and use everything the
   final system should be able to do;
2. save `/dev/secpolgenerate/policy` from the target; it already holds the
   rules for the drivers and HAM as they were observed;
3. build again with `--secpol=secure --policy=<that file>`.

The files in [`../policy`](../policy) are the same driver rules written by
hand, with the reason for each; `vbox-x86_64.secpol` uses them in place of
the generated ones.

## What the option adds to the image

- the driver, `qcandump`, `qcansend`, `canopen-node`, `canopen-demo`,
  `canctl`, `ham` and `hamctrl` in `/system/bin`;
- two lines in the post-start script: `ham`, then the driver with `-H`
  (supervision) and `-U 77:77` (drop root);
- with `--secpol`, the same commands through `on -T ham_t` and
  `on -T can_gsusb_t`, the launcher for HAM restarts (`-P`), and the
  interrupt number the policy names (`-I 23` on x86_64);
- the group `can` (gid 77).
