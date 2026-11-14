/*
 * Copyright 2026 can-gsusb contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * qcandump: print every frame that arrives on a QNX CAN receive mailbox.
 *
 * It blocks in the driver until a frame arrives (no polling), which is the
 * normal way for a QNX client to wait on a resource manager.
 */
#include <devctl.h>
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "canio.h"

static void usage(void) {
    fputs("Usage: qcandump [-n count] [device]\n"
          "\n"
          "  device    receive mailbox (default /dev/can0/rx0)\n"
          "  -n count  stop after this many frames (default: run until killed)\n"
          "\n"
          "Output: seconds.microseconds  id  [length]  data bytes\n"
          "An identifier printed with 8 hex digits is a 29-bit one; R marks a remote frame.\n",
          stderr);
}

int main(int argc, char *argv[]) {
    const char   *path = "/dev/can0/rx0";
    unsigned long limit = 0, seen = 0;
    int           fd, c;

    while ((c = getopt(argc, argv, "n:h")) != -1) {
        switch (c) {
            case 'n':
                limit = strtoul(optarg, NULL, 0);
                break;
            default:
                usage();
                return c == 'h' ? EXIT_SUCCESS : EXIT_FAILURE;
        }
    }
    if (optind < argc) path = argv[optind];

    fd = open(path, O_RDWR);
    if (fd == -1) {
        fprintf(stderr, "qcandump: %s: %s\n", path, strerror(errno));
        return EXIT_FAILURE;
    }
    setvbuf(stdout, NULL, _IOLBF, 0);

    while (limit == 0 || seen < limit) {
        struct can_msg msg;
        int            rc;

        memset(&msg, 0, sizeof(msg));
        rc = devctl(fd, CAN_DEVCTL_RX_FRAME_RAW_BLOCK, &msg, sizeof(msg), NULL);
        if (rc == EINTR) continue;
        if (rc != EOK) {
            fprintf(stderr, "qcandump: %s: %s\n", path, strerror(rc));
            close(fd);
            return EXIT_FAILURE;
        }
        seen++;

        printf("%6u.%06u  ", msg.ext.timestamp / 1000000u, msg.ext.timestamp % 1000000u);
        if (msg.ext.is_extended_mid) {
            printf("%08X", canio_id(&msg));
        } else {
            printf("     %03X", canio_id(&msg));
        }
        printf("  [%u] ", msg.len);
        if (msg.ext.is_remote_frame) {
            printf(" R");
        } else {
            for (unsigned i = 0; i < msg.len && i < CAN_MSG_DATA_MAX_CAN; i++) printf(" %02X", msg.dat[i]);
        }
        putchar('\n');
    }
    close(fd);
    return EXIT_SUCCESS;
}
