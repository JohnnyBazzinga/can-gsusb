/*
 * Copyright 2026 can-gsusb contributors
 * SPDX-License-Identifier: Apache-2.0
 */
#ifndef CAN_GSUSB_DRIVER_H
#define CAN_GSUSB_DRIVER_H

#include <stdint.h>
#include <sys/can_dcmd.h>

typedef enum { TRANSPORT_GSUSB, TRANSPORT_LOOPBACK, TRANSPORT_VBUS } transport_kind_t;

typedef struct options {
    transport_kind_t transport;
    unsigned    unit;         /* /dev/can<unit>/ */
    CANDEV_MODE mode;         /* raw frames or per-mailbox I/O */
    unsigned    num_rx;       /* receive mailboxes (always 1 in raw mode) */
    unsigned    num_tx;       /* transmit mailboxes (always 1 in raw mode) */
    int         mid_extended; /* mailbox MIDs are 29-bit identifiers */
    uint32_t    bitrate;
    uint32_t    sample_point; /* tenths of a percent, 0 = default */
    int         listen_only;
    int         hw_loopback;
    unsigned    channel;
    uint32_t    usb_vid, usb_pid;
    const char *usb_serial;   /* USB serial number of the adapter to use, or NULL */
    unsigned    msgq_size;
    unsigned    waitq_size;
    const char *user;         /* "uid:gid" or "name" to switch to, or NULL */
    int         verbosity;
    int         foreground;   /* also log to stderr */
    int         event_irq;    /* interrupt number used to register the event
                                 pulse with libcan, -1 = pick automatically */
    const char *ha_restart_cmd; /* command line HAM restarts the driver with,
                                   or NULL when HAM supervision is off */
} options_t;

void options_defaults(options_t *opt);

/*
 * Runs the driver until it is asked to stop (SIGTERM). Returns EOK on a
 * clean shutdown or an errno value if start-up failed.
 */
int driver_run(const options_t *opt);

#endif
