/*
 * Copyright 2026 can-gsusb contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * Virtual CAN controller with no hardware behind it. Every frame handed to
 * send() comes straight back through the rx callback, which is what a
 * controller in internal loopback mode does. It lets the complete driver
 * (libcan resource manager, devctls, client wake-up) run on a QEMU or
 * VirtualBox image with no adapter attached.
 */
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "transport.h"

/* Limits of an imaginary controller, so that timing devctls have an answer. */
static const bt_const_t LOOPBACK_LIMITS = {
    .fclk = 48000000,
    .tseg1_min = 1,
    .tseg1_max = 16,
    .tseg2_min = 1,
    .tseg2_max = 8,
    .sjw_max = 4,
    .brp_min = 1,
    .brp_max = 1024,
    .brp_inc = 1,
};

const bt_const_t *transport_virtual_limits(void) { return &LOOPBACK_LIMITS; }

typedef struct loopback {
    transport_t        base;
    transport_events_t ev;
    void              *ctx;
    bt_t               timing;
    int                listen_only;
    int                started;
} loopback_t;

static uint32_t now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)((uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u);
}

static int loopback_start(transport_t *t) {
    loopback_t *lb = (loopback_t *)t;
    lb->started = 1;
    lb->ev.link(lb->ctx, 1);
    return EOK;
}

static int loopback_send(transport_t *t, const gcan_frame_t *frame) {
    loopback_t  *lb = (loopback_t *)t;
    gcan_frame_t echo;

    if (!lb->started) return ENETDOWN;
    /* A listen-only controller never drives the bus, so nothing comes back. */
    if (lb->listen_only) return EOK;

    echo = *frame;
    echo.ts_us = now_us();
    lb->ev.rx(lb->ctx, &echo);
    return EOK;
}

static int loopback_set_timing(transport_t *t, const bt_t *bt) {
    loopback_t *lb = (loopback_t *)t;
    bt_t        checked = *bt;

    if (bt_validate(&LOOPBACK_LIMITS, &checked) != 0) return EINVAL;
    lb->timing = checked;
    return EOK;
}

static void loopback_get_info(transport_t *t, transport_info_t *info) {
    loopback_t *lb = (loopback_t *)t;

    memset(info, 0, sizeof(*info));
    snprintf(info->description, sizeof(info->description), "can-gsusb virtual loopback");
    info->link_up = lb->started;
    info->have_timing = 1;
    info->limits = LOOPBACK_LIMITS;
    info->timing = lb->timing;
}

static void loopback_destroy(transport_t *t) { free(t); }

transport_t *transport_loopback_create(const transport_cfg_t *cfg, const transport_events_t *ev, void *ctx) {
    loopback_t *lb = calloc(1, sizeof(*lb));

    if (lb == NULL) {
        errno = ENOMEM;
        return NULL;
    }
    if (bt_calc(&LOOPBACK_LIMITS, cfg->bitrate, cfg->sample_point, &lb->timing) != 0) {
        free(lb);
        errno = EINVAL;
        return NULL;
    }
    lb->base.name = "loopback";
    lb->base.start = loopback_start;
    lb->base.send = loopback_send;
    lb->base.set_timing = loopback_set_timing;
    lb->base.get_info = loopback_get_info;
    lb->base.destroy = loopback_destroy;
    lb->ev = *ev;
    lb->ctx = ctx;
    lb->listen_only = cfg->listen_only;
    return &lb->base;
}
