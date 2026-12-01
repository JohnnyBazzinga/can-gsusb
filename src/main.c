/*
 * Copyright 2026 can-gsusb contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * can-gsusb: QNX 8.0 CAN driver for gs_usb (candleLight) USB adapters.
 */
#include <errno.h>
#include <process.h>
#include <limits.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "driver.h"
#include "log.h"
#include "transport.h"

#define CAN_GSUSB_VERSION "0.1.0"

static void usage(FILE *out) {
    fputs(
        "can-gsusb " CAN_GSUSB_VERSION " - QNX CAN driver for gs_usb (candleLight) USB adapters\n"
        "\n"
        "Usage: can-gsusb [options]\n"
        "\n"
        "  -t transport  gsusb (default): a USB adapter\n"
        "                loopback: no hardware; frames sent on tx mailboxes come\n"
        "                back on rx mailboxes\n"
        "                vbus: no hardware; all drivers started with -t vbus and\n"
        "                different units (0 to 7) share one virtual bus\n"
        "  -u unit       CAN unit number; devices appear under /dev/can<unit>/ (default 0)\n"
        "  -b bitrate    bus bit rate in bit/s (default 500000)\n"
        "  -s permille   sample point in tenths of a percent (default 875)\n"
        "  -m mode       raw (default): one rx and one tx mailbox carrying any frame\n"
        "                io: several mailboxes, each with its own MID and filter\n"
        "  -r count      receive mailboxes in io mode (default 2)\n"
        "  -x count      transmit mailboxes in io mode (default 1)\n"
        "  -e            mailbox MIDs are 29-bit extended identifiers (default 11-bit)\n"
        "  -d vid:pid    only use the USB adapter with this vendor:product id (hex)\n"
        "  -S serial     only use the USB adapter with this serial number; needed\n"
        "                when two adapters of the same kind are plugged in\n"
        "  -p            list the adapters plugged in, with their serial numbers and\n"
        "                what they report, and exit (honours -d and -S)\n"
        "  -c channel    channel on a multi-channel adapter (default 0)\n"
        "  -l            listen-only: never transmit or acknowledge\n"
        "  -L            controller-internal loopback, for testing one adapter alone\n"
        "  -q count      frames queued per mailbox (default 64)\n"
        "  -w count      clients that may block on one mailbox (default 16)\n"
        "  -U user       switch to this user after start-up (name or uid:gid)\n"
        "  -H            supervise with the High Availability Manager (ham must be\n"
        "                running): restart the driver if it dies or stops responding\n"
        "  -P launcher   words put in front of the restart command used with -H,\n"
        "                starting with a full path, e.g. \"/proc/boot/on -T can_gsusb_t\"\n"
        "                under a security policy\n"
        "  -I irq        interrupt number through which the event pulse is registered\n"
        "                with libcan (default: chosen automatically; never left attached)\n"
        "  -v            more logging; repeat for debug output\n"
        "  -f            also log to stderr\n"
        "  -h            this help\n"
        "\n"
        "Example: can-gsusb -u 0 -b 250000 -U 100:100\n"
        "         canctl -u0,rx0 -r      # read a frame (raw mode devices: rx0, tx1)\n"
        "MIDs follow canctl: 11-bit ids in bits 18..28, 29-bit ids in bits 0..28.\n",
        out);
}

static int parse_uint(const char *text, unsigned long min, unsigned long max, unsigned long *value) {
    char *end = NULL;

    errno = 0;
    *value = strtoul(text, &end, 0);
    if (errno != 0 || end == text || *end != '\0') return -1;
    if (*value < min || *value > max) return -1;
    return 0;
}

static int parse_vid_pid(const char *text, uint32_t *vid, uint32_t *pid) {
    unsigned v, p;
    char     tail;

    if (sscanf(text, "%4x:%4x%c", &v, &p, &tail) != 2 || v == 0) return -1;
    *vid = v;
    *pid = p;
    return 0;
}

/* Appends `word` to `out`, quoted the way HAM expects if it contains spaces. */
static int append_word(char *out, size_t size, const char *word) {
    size_t      used = strlen(out);
    const char *quote = strchr(word, ' ') != NULL ? "\"" : "";
    int         n = snprintf(out + used, size - used, "%s%s%s%s", used ? " " : "", quote, word, quote);

    return (n < 0 || (size_t)n >= size - used) ? -1 : 0;
}

/*
 * Builds the command line HAM uses to start the driver again: an optional
 * launcher prefix, the full path of this executable and its arguments.
 */
static int build_restart_cmd(char *out, size_t size, const char *prefix, int argc, char *argv[]) {
    char self[PATH_MAX];

    out[0] = '\0';
    if (_cmdname(self) == NULL) return -1;
    if (prefix != NULL && snprintf(out, size, "%s", prefix) >= (int)size) return -1;
    if (append_word(out, size, self) != 0) return -1;
    for (int i = 1; i < argc; i++) {
        if (append_word(out, size, argv[i]) != 0) return -1;
    }
    return 0;
}

void options_defaults(options_t *opt) {
    memset(opt, 0, sizeof(*opt));
    opt->transport = TRANSPORT_GSUSB;
    opt->mode = CANDEV_MODE_RAW_FRAME;
    opt->num_rx = 2;
    opt->num_tx = 1;
    opt->bitrate = 500000;
    opt->msgq_size = 64;
    opt->waitq_size = 16;
    opt->event_irq = -1;
}

int main(int argc, char *argv[]) {
    static char   restart_cmd[2048];
    options_t     opt;
    unsigned long n;
    const char   *ha_prefix = NULL;
    int           c, rc, ha = 0, probe = 0;

    options_defaults(&opt);
    while ((c = getopt(argc, argv, "t:u:b:s:m:r:x:ed:S:pc:lLq:w:U:I:HP:vfh")) != -1) {
        int bad = 0;

        switch (c) {
            case 't':
                if (strcmp(optarg, "gsusb") == 0) opt.transport = TRANSPORT_GSUSB;
                else if (strcmp(optarg, "loopback") == 0) opt.transport = TRANSPORT_LOOPBACK;
                else if (strcmp(optarg, "vbus") == 0) opt.transport = TRANSPORT_VBUS;
                else bad = 1;
                break;
            case 'u':
                if ((bad = parse_uint(optarg, 0, 99, &n)) == 0) opt.unit = (unsigned)n;
                break;
            case 'b':
                if ((bad = parse_uint(optarg, 1000, 1000000, &n)) == 0) opt.bitrate = (uint32_t)n;
                break;
            case 's':
                if ((bad = parse_uint(optarg, 500, 950, &n)) == 0) opt.sample_point = (uint32_t)n;
                break;
            case 'm':
                if (strcmp(optarg, "raw") == 0) opt.mode = CANDEV_MODE_RAW_FRAME;
                else if (strcmp(optarg, "io") == 0) opt.mode = CANDEV_MODE_IO;
                else bad = 1;
                break;
            case 'r':
                if ((bad = parse_uint(optarg, 1, 32, &n)) == 0) opt.num_rx = (unsigned)n;
                break;
            case 'x':
                if ((bad = parse_uint(optarg, 1, 32, &n)) == 0) opt.num_tx = (unsigned)n;
                break;
            case 'e':
                opt.mid_extended = 1;
                break;
            case 'd':
                bad = parse_vid_pid(optarg, &opt.usb_vid, &opt.usb_pid);
                break;
            case 'S':
                bad = optarg[0] == '\0';
                opt.usb_serial = optarg;
                break;
            case 'p':
                probe = 1;
                break;
            case 'c':
                if ((bad = parse_uint(optarg, 0, 15, &n)) == 0) opt.channel = (unsigned)n;
                break;
            case 'l':
                opt.listen_only = 1;
                break;
            case 'L':
                opt.hw_loopback = 1;
                break;
            case 'q':
                if ((bad = parse_uint(optarg, 1, 4096, &n)) == 0) opt.msgq_size = (unsigned)n;
                break;
            case 'w':
                if ((bad = parse_uint(optarg, 1, 256, &n)) == 0) opt.waitq_size = (unsigned)n;
                break;
            case 'U':
                opt.user = optarg;
                break;
            case 'H':
                ha = 1;
                break;
            case 'P':
                ha_prefix = optarg;
                break;
            case 'I':
                if ((bad = parse_uint(optarg, 0, 4095, &n)) == 0) opt.event_irq = (int)n;
                break;
            case 'v':
                opt.verbosity++;
                break;
            case 'f':
                opt.foreground = 1;
                break;
            case 'h':
                usage(stdout);
                return EXIT_SUCCESS;
            default:
                usage(stderr);
                return EXIT_FAILURE;
        }
        if (bad) {
            fprintf(stderr, "can-gsusb: invalid value '%s' for -%c\n", optarg, c);
            return EXIT_FAILURE;
        }
    }
    if (optind < argc) {
        fprintf(stderr, "can-gsusb: unexpected argument '%s'\n", argv[optind]);
        return EXIT_FAILURE;
    }
    if (opt.mode == CANDEV_MODE_RAW_FRAME) {
        opt.num_rx = 1;
        opt.num_tx = 1;
    }

    if (probe) {
        transport_cfg_t cfg = {.usb_vid = opt.usb_vid, .usb_pid = opt.usb_pid, .usb_serial = opt.usb_serial};

        /* Errors go to the terminal: a probe is run by hand. */
        (void)log_init(opt.verbosity, 1);
        rc = transport_gsusb_probe(&cfg);
        if (rc != EOK && rc != ENODEV) fprintf(stderr, "can-gsusb: %s\n", strerror(rc));
        return rc == EOK ? EXIT_SUCCESS : EXIT_FAILURE;
    }

    if (ha) {
        if (ha_prefix != NULL && ha_prefix[0] != '/') {
            /* HAM starts the command as given; it does not search PATH. */
            fprintf(stderr, "can-gsusb: the -P launcher must start with a full path, e.g. /proc/boot/on\n");
            return EXIT_FAILURE;
        }
        if (build_restart_cmd(restart_cmd, sizeof(restart_cmd), ha_prefix, argc, argv) != 0) {
            fprintf(stderr, "can-gsusb: cannot build the restart command line for -H\n");
            return EXIT_FAILURE;
        }
        opt.ha_restart_cmd = restart_cmd;
    } else if (ha_prefix != NULL) {
        fprintf(stderr, "can-gsusb: -P only makes sense together with -H\n");
        return EXIT_FAILURE;
    }

    /*
     * The terminal or pipe behind stderr may go away while the driver keeps
     * running; a log line written to it must not kill the driver.
     */
    signal(SIGPIPE, SIG_IGN);

    rc = log_init(opt.verbosity, opt.foreground);
    if (rc != 0) fprintf(stderr, "can-gsusb: slog2 unavailable (%s), logging to stderr\n", strerror(rc));

    rc = driver_run(&opt);
    if (rc != EOK) {
        fprintf(stderr, "can-gsusb: %s\n", strerror(rc));
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
