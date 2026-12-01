# CANopen on can-gsusb

`canopen-node` is a CANopen node for QNX 8.0. It runs the open-source
[CANopenNode](https://github.com/CANopenNode/CANopenNode) stack (v4.1,
Apache-2.0, included as a git submodule) on top of a QNX CAN driver, and
shows that a complete fieldbus protocol works through can-gsusb: NMT,
heartbeat, SDO and PDO handling, driven by a 1 ms cycle.

What is written here is the QNX side of the stack:

| File | Contents |
|---|---|
| `CO_driver_qnx.c`, `CO_driver_target.h` | CANopenNode CAN driver layer on the QNX CAN client interface (`sys/can_dcmd.h`): a receive thread blocked in the driver, transmit with retry |
| `main.c` | the node: 1 ms cycle with `clock_nanosleep`, and the CiA 309-3 command gateway on standard input |
| `demo.sh` | a scripted run that checks its own results |

The object dictionary is CANopenNode's DS301 example (`example/OD.c`).

## Build

```sh
git submodule update --init      # fetches CANopenNode
make demo                        # build/<arch>/canopen-node
```

## Run

Two CAN interfaces on one bus are needed. Without hardware, the virtual bus
of can-gsusb provides them:

```sh
can-gsusb -t vbus -u 0 &
can-gsusb -t vbus -u 1 &

canopen-node -u 1 -i 10 &        # a CANopen device, node 10, on can1
canopen-node -u 0 -i 1 -g        # a gateway, node 1, on can0; type commands:
```

```
[1] 10 r 0x1017 0 u16            read the device's heartbeat time
[1] 0
[2] 10 w 0x1017 0 u16 500        heartbeat every 500 ms
[2] OK
[3] 10 preop                     NMT: put the device in pre-operational state
[3] OK
help                             all commands
```

Each command starts with a sequence number in brackets and the node id it
addresses; the gateway stops when its input ends.

`demo.sh` runs the same exchange unattended, with a third node listening on
the bus, and checks the answers and the heartbeats. Between two adapters on
a real bus there is no third node: `CANOPEN_LISTEN=none demo.sh` then checks
the answers only.

```
--- bus traffic seen by a third node (first 24 frames)
   553.782444       60A  [8]  2B 17 10 00 C8 00 00 00    SDO write 0x1017 = 200
   553.784343       58A  [8]  60 17 10 00 00 00 00 00    SDO answer
   553.784562       70A  [1]  05                         heartbeat, operational
   553.985920       70A  [1]  05
   ...
   556.792567       000  [2]  80 0A                      NMT pre-operational
PASS  heartbeat time reads back as 200
PASS  operational heartbeats on the bus (70A#05)
...
CANopen demonstration passed
```

(The comments on the right are added here; the script prints the frames.)

With two USB adapters wired to each other the same commands apply, with the
drivers started as `can-gsusb -u 0` and `can-gsusb -u 1 -d <vid:pid>`.
