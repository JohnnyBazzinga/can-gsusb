/*
 * Copyright 2026 can-gsusb contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * canopen-node: a CANopen node for QNX 8.0 built on CANopenNode, using a
 * QNX CAN driver through /dev/can<unit>/. It shows a complete protocol
 * stack running on top of can-gsusb.
 *
 * Every instance is a CANopen device with the DS301 example object
 * dictionary (heartbeat producer, SDO server, PDOs). With -g it is also a
 * gateway: it reads CiA 309-3 commands from standard input, acts as NMT
 * master and SDO client on the bus, and prints the answers.
 */
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "CANopen.h"
#include "OD.h"

#define NMT_CONTROL                                                                                                   \
    (CO_NMT_STARTUP_TO_OPERATIONAL | CO_NMT_ERR_ON_ERR_REG | CO_ERR_REG_GENERIC_ERR | CO_ERR_REG_COMMUNICATION)
#define FIRST_HB_TIME_MS        500
#define SDO_SRV_TIMEOUT_TIME_MS 1000
#define SDO_CLI_TIMEOUT_TIME_MS 500
#define CYCLE_NS                1000000L /* the stack is run once a millisecond */
#define GATEWAY_LINGER_US       1500000  /* time for answers after the last command */

static volatile sig_atomic_t stop_requested;

static void on_signal(int signo) {
    (void)signo;
    stop_requested = 1;
}

static void usage(FILE *out) {
    fputs("canopen-node - CANopen node on a QNX CAN driver (CANopenNode on can-gsusb)\n"
          "\n"
          "Usage: canopen-node [-u unit] [-i node-id] [-g]\n"
          "\n"
          "  -u unit     CAN unit; uses /dev/can<unit>/rx0 and /dev/can<unit>/tx1 (default 0)\n"
          "  -i node-id  CANopen node id, 1 to 127 (default 10)\n"
          "  -g          gateway: read CiA 309-3 commands from standard input and print\n"
          "              the answers; makes this node the NMT master and an SDO client.\n"
          "              The node stops when the input ends.\n"
          "  -h          this help\n"
          "\n"
          "Gateway commands, for a device with node id 10:\n"
          "  [1] 10 start                    NMT: enter operational\n"
          "  [2] 10 r 0x1017 0 u16           SDO: read the heartbeat time\n"
          "  [3] 10 w 0x1017 0 u16 500       SDO: heartbeat every 500 ms\n"
          "  help                            all commands\n",
          out);
}

/* Prints what the gateway answers. */
static size_t gateway_output(void *object, const char *buf, size_t count, uint8_t *connectionOK) {
    (void)object;
    fwrite(buf, 1, count, stdout);
    fflush(stdout);
    *connectionOK = 1;
    return count;
}

/* Passes whatever has arrived on standard input to the gateway. */
static void gateway_input(CO_GTWA_t *gtwa, int *open_flag) {
    char    buf[256];
    size_t  space = CO_GTWA_write_getSpace(gtwa);
    ssize_t n;

    if (!*open_flag || space == 0) return;
    n = read(STDIN_FILENO, buf, space < sizeof(buf) ? space : sizeof(buf));
    if (n > 0) {
        CO_GTWA_write(gtwa, buf, (size_t)n);
    } else if (n == 0 || (errno != EAGAIN && errno != EINTR)) {
        *open_flag = 0; /* end of input */
    }
}

static int64_t elapsed_us(const struct timespec *from, const struct timespec *to) {
    return (int64_t)(to->tv_sec - from->tv_sec) * 1000000 + (to->tv_nsec - from->tv_nsec) / 1000;
}

int main(int argc, char *argv[]) {
    static co_qnx_can_t can;
    CO_t               *CO;
    CO_NMT_reset_cmd_t  reset = CO_RESET_NOT;
    CO_ReturnError_t    err;
    struct sigaction    sa;
    struct timespec     next, last, now;
    uint32_t            heap_used = 0;
    unsigned            unit = 0;
    uint8_t             node_id = 10;
    int64_t             linger_us = GATEWAY_LINGER_US;
    int                 gateway = 0, stdin_open = 0, rx_started = 0, c, rc;
    char                rx_path[32], tx_path[32];

    while ((c = getopt(argc, argv, "u:i:gh")) != -1) {
        char *end = NULL;
        long  v;

        switch (c) {
            case 'u':
                v = strtol(optarg, &end, 10);
                if (end == optarg || *end != '\0' || v < 0 || v > 99) {
                    fprintf(stderr, "canopen-node: invalid unit '%s'\n", optarg);
                    return EXIT_FAILURE;
                }
                unit = (unsigned)v;
                break;
            case 'i':
                v = strtol(optarg, &end, 0);
                if (end == optarg || *end != '\0' || v < 1 || v > 127) {
                    fprintf(stderr, "canopen-node: invalid node id '%s' (1 to 127)\n", optarg);
                    return EXIT_FAILURE;
                }
                node_id = (uint8_t)v;
                break;
            case 'g':
                gateway = 1;
                break;
            case 'h':
                usage(stdout);
                return EXIT_SUCCESS;
            default:
                usage(stderr);
                return EXIT_FAILURE;
        }
    }
    if (optind < argc) {
        usage(stderr);
        return EXIT_FAILURE;
    }

    snprintf(rx_path, sizeof(rx_path), "/dev/can%u/rx0", unit);
    snprintf(tx_path, sizeof(tx_path), "/dev/can%u/tx1", unit);
    rc = co_qnx_can_open(&can, rx_path, tx_path);
    if (rc != 0) {
        fprintf(stderr, "canopen-node: cannot open %s and %s: %s (is the CAN driver running in raw mode?)\n", rx_path,
                tx_path, strerror(rc));
        return EXIT_FAILURE;
    }

    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_signal;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
    signal(SIGPIPE, SIG_IGN);
    setvbuf(stdout, NULL, _IOLBF, 0);

    CO = CO_new(NULL, &heap_used);
    if (CO == NULL) {
        fprintf(stderr, "canopen-node: out of memory\n");
        return EXIT_FAILURE;
    }
    if (gateway) {
        fcntl(STDIN_FILENO, F_SETFL, fcntl(STDIN_FILENO, F_GETFL) | O_NONBLOCK);
        stdin_open = 1;
    }

    while (reset != CO_RESET_APP && reset != CO_RESET_QUIT && !stop_requested) {
        uint32_t err_info = 0;

        /* (Re)start CANopen communication. */
        CO->CANmodule->CANnormal = false;
        CO_CANsetConfigurationMode(&can);
        CO_CANmodule_disable(CO->CANmodule);
        err = CO_CANinit(CO, &can, 0);
        if (err != CO_ERROR_NO) {
            fprintf(stderr, "canopen-node: CAN initialisation failed (%d)\n", err);
            return EXIT_FAILURE;
        }
        err = CO_CANopenInit(CO, NULL, NULL, OD, NULL, NMT_CONTROL, FIRST_HB_TIME_MS, SDO_SRV_TIMEOUT_TIME_MS,
                             SDO_CLI_TIMEOUT_TIME_MS, false, node_id, &err_info);
        if (err == CO_ERROR_NO) err = CO_CANopenInitPDO(CO, CO->em, OD, node_id, &err_info);
        if (err != CO_ERROR_NO) {
            if (err == CO_ERROR_OD_PARAMETERS) {
                fprintf(stderr, "canopen-node: object dictionary entry 0x%X is wrong\n", (unsigned)err_info);
            } else {
                fprintf(stderr, "canopen-node: CANopen initialisation failed (%d)\n", err);
            }
            return EXIT_FAILURE;
        }
        CO_GTWA_initRead(CO->gtwa, gateway_output, NULL);

        if (!rx_started) {
            rc = co_qnx_rx_start(CO->CANmodule);
            if (rc != 0) {
                fprintf(stderr, "canopen-node: cannot start the receive thread: %s\n", strerror(rc));
                return EXIT_FAILURE;
            }
            rx_started = 1;
        }
        CO_CANsetNormalMode(CO->CANmodule);
        fprintf(stderr, "canopen-node: node %u running on /dev/can%u%s\n", node_id, unit,
                gateway ? ", gateway commands on standard input" : "");

        reset = CO_RESET_NOT;
        clock_gettime(CLOCK_MONOTONIC, &last);
        next = last;
        while (reset == CO_RESET_NOT && !stop_requested) {
            uint32_t dt_us;
            bool_t   sync_was = false;

            next.tv_nsec += CYCLE_NS;
            if (next.tv_nsec >= 1000000000L) {
                next.tv_nsec -= 1000000000L;
                next.tv_sec++;
            }
            clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
            clock_gettime(CLOCK_MONOTONIC, &now);
            dt_us = (uint32_t)elapsed_us(&last, &now);
            last = now;

            /* Time-critical part: SYNC and process data. */
            CO_LOCK_OD(CO->CANmodule);
            if (!CO->nodeIdUnconfigured && CO->CANmodule->CANnormal) {
#if (CO_CONFIG_SYNC) & CO_CONFIG_SYNC_ENABLE
                sync_was = CO_process_SYNC(CO, dt_us, NULL);
#endif
#if (CO_CONFIG_PDO) & CO_CONFIG_RPDO_ENABLE
                CO_process_RPDO(CO, sync_was, dt_us, NULL);
#endif
#if (CO_CONFIG_PDO) & CO_CONFIG_TPDO_ENABLE
                CO_process_TPDO(CO, sync_was, dt_us, NULL);
#endif
            }
            CO_UNLOCK_OD(CO->CANmodule);

            /* Everything else: NMT, heartbeat, SDO, emergency, gateway. */
            if (gateway) gateway_input(CO->gtwa, &stdin_open);
            reset = CO_process(CO, gateway, dt_us, NULL);

            /* A gateway whose input has ended waits for the last answers. */
            if (gateway && !stdin_open) {
                linger_us -= dt_us;
                if (linger_us <= 0) stop_requested = 1;
            }
        }
    }

    CO_CANsetConfigurationMode(&can);
    CO_CANmodule_disable(CO->CANmodule);
    fprintf(stderr, "canopen-node: node %u stopped\n", node_id);
    return EXIT_SUCCESS;
}
