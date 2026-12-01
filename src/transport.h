/*
 * Copyright 2026 can-gsusb contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * A transport moves CAN frames between the driver core and a CAN
 * controller. Three exist: `gsusb` (a USB adapter through io-usb-otg),
 * `loopback` (no hardware; every transmitted frame is received back) and
 * `vbus` (no hardware; a virtual bus between driver instances).
 */
#ifndef CAN_GSUSB_TRANSPORT_H
#define CAN_GSUSB_TRANSPORT_H

#include <stdint.h>

#include "bittiming.h"
#include "can_frame.h"

/*
 * Callbacks into the driver core. They may be called from any thread, so
 * the core only queues work and wakes the resource-manager thread.
 */
typedef struct transport_events {
    void (*rx)(void *ctx, const gcan_frame_t *frame);
    void (*tx_ready)(void *ctx); /* send() may succeed again after EAGAIN */
    void (*link)(void *ctx, int up);
} transport_events_t;

typedef struct transport_cfg {
    uint32_t bitrate;
    uint32_t sample_point; /* tenths of a percent, 0 = default */
    int      listen_only;
    int      hw_loopback;  /* controller-internal loopback, if supported */
    unsigned unit;         /* CAN unit number of this driver instance */
    unsigned channel;      /* channel index on a multi-channel adapter */
    uint32_t usb_vid;      /* 0 = any known adapter */
    uint32_t usb_pid;
    const char *usb_serial; /* only the adapter with this serial number; NULL = any */
    int      usb_argc;     /* passed through to usbd_connect() */
    char   **usb_argv;
} transport_cfg_t;

typedef struct transport_info {
    char     description[64];
    int      link_up;
    int      have_timing; /* limits and timing below are valid */
    bt_const_t limits;
    bt_t     timing;
    uint32_t tx_errors;   /* frames the transport failed to hand over */
} transport_info_t;

typedef struct transport transport_t;
struct transport {
    const char *name;
    /* Starts operation. A USB adapter may be plugged in later. */
    int (*start)(transport_t *t);
    /*
     * Queues one frame for transmission. Returns EOK, EAGAIN when the
     * controller has no free slot (tx_ready() follows), or ENETDOWN when
     * no controller is present.
     */
    int (*send)(transport_t *t, const gcan_frame_t *frame);
    /* Applies new bit timing; values are validated against the limits. */
    int (*set_timing)(transport_t *t, const bt_t *bt);
    void (*get_info)(transport_t *t, transport_info_t *info);
    void (*destroy)(transport_t *t);
};

/* Each returns NULL with errno set on failure. */
transport_t *transport_loopback_create(const transport_cfg_t *cfg, const transport_events_t *ev, void *ctx);
transport_t *transport_gsusb_create(const transport_cfg_t *cfg, const transport_events_t *ev, void *ctx);
transport_t *transport_vbus_create(const transport_cfg_t *cfg, const transport_events_t *ev, void *ctx);

/*
 * Prints the gs_usb adapters connected to this machine (honouring usb_vid,
 * usb_pid and usb_serial) and the other USB devices, on stdout. Starts no
 * CAN traffic. Returns EOK if at least one adapter answered, ENODEV if none
 * did, or the error that kept it from asking.
 */
int transport_gsusb_probe(const transport_cfg_t *cfg);

/* Bit-timing limits of the imaginary controller behind loopback and vbus. */
const bt_const_t *transport_virtual_limits(void);

#endif
