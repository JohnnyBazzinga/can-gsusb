/*
 * Copyright 2026 can-gsusb contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * qcansend: send one CAN frame through a QNX CAN transmit mailbox.
 *
 * The frame is written the way CAN people usually write one:
 *     123#DEADBEEF        11-bit id 0x123, four data bytes
 *     18DAF110#0210       29-bit id (8 hex digits), two data bytes
 *     123#R               remote frame
 */
#include <ctype.h>
#include <devctl.h>
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "canio.h"

static void usage(void) {
    fputs("Usage: qcansend [-c count] [-i ms] [device] <id>#<data>\n"
          "\n"
          "  device    transmit mailbox (default /dev/can0/tx1)\n"
          "  id        3 hex digits for an 11-bit id, 8 for a 29-bit id\n"
          "  data      up to 8 bytes as hex digit pairs, or R for a remote frame\n"
          "  -c count  send the frame this many times (default 1)\n"
          "  -i ms     pause between frames in milliseconds (default 0)\n"
          "\n"
          "Example: qcansend 123#DEADBEEF\n",
          stderr);
}

static int hex_nibble(int ch) {
    if (ch >= '0' && ch <= '9') return ch - '0';
    ch = tolower(ch);
    if (ch >= 'a' && ch <= 'f') return ch - 'a' + 10;
    return -1;
}

/* Parses "<id>#<data>" into a raw CAN message. Returns 0, or -1 if malformed. */
static int parse_frame(const char *text, struct can_msg *msg) {
    const char *hash = strchr(text, '#');
    size_t      id_len;
    uint32_t    id = 0;

    if (hash == NULL) return -1;
    id_len = (size_t)(hash - text);
    if (id_len != 3 && id_len != 8) return -1;
    for (size_t i = 0; i < id_len; i++) {
        int n = hex_nibble((unsigned char)text[i]);
        if (n < 0) return -1;
        id = (id << 4) | (uint32_t)n;
    }

    memset(msg, 0, sizeof(*msg));
    msg->ext.is_extended_mid = id_len == 8;
    if (id > (id_len == 8 ? CANIO_EID_MAX : CANIO_SID_MAX)) return -1;
    msg->mid = canio_mid(id, id_len == 8);

    text = hash + 1;
    if ((text[0] == 'R' || text[0] == 'r') && text[1] == '\0') {
        msg->ext.is_remote_frame = 1;
        return 0;
    }
    while (*text != '\0') {
        int hi = hex_nibble((unsigned char)text[0]);
        int lo = hi < 0 ? -1 : hex_nibble((unsigned char)text[1]);

        if (lo < 0 || msg->len >= CAN_MSG_DATA_MAX_CAN) return -1;
        msg->dat[msg->len++] = (uint8_t)((hi << 4) | lo);
        text += 2;
    }
    return 0;
}

int main(int argc, char *argv[]) {
    const char    *path = "/dev/can0/tx1";
    unsigned long  count = 1, interval_ms = 0;
    struct can_msg msg;
    int            fd, c;

    while ((c = getopt(argc, argv, "c:i:h")) != -1) {
        switch (c) {
            case 'c':
                count = strtoul(optarg, NULL, 0);
                break;
            case 'i':
                interval_ms = strtoul(optarg, NULL, 0);
                break;
            default:
                usage();
                return c == 'h' ? EXIT_SUCCESS : EXIT_FAILURE;
        }
    }
    if (argc - optind == 2) {
        path = argv[optind++];
    }
    if (argc - optind != 1 || parse_frame(argv[optind], &msg) != 0) {
        usage();
        return EXIT_FAILURE;
    }

    fd = open(path, O_RDWR);
    if (fd == -1) {
        fprintf(stderr, "qcansend: %s: %s\n", path, strerror(errno));
        return EXIT_FAILURE;
    }
    for (unsigned long i = 0; i < count; i++) {
        int rc = devctl(fd, CAN_DEVCTL_TX_FRAME_RAW, &msg, sizeof(msg), NULL);
        if (rc != EOK) {
            fprintf(stderr, "qcansend: %s: %s\n", path, strerror(rc));
            close(fd);
            return EXIT_FAILURE;
        }
        if (interval_ms != 0 && i + 1 < count) usleep((useconds_t)(interval_ms * 1000));
    }
    close(fd);
    return EXIT_SUCCESS;
}
