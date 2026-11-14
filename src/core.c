/*
 * Copyright 2026 can-gsusb contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * Driver core: the glue between a transport and the QNX CAN DDK (libcan).
 *
 * libcan owns the resource manager under /dev/can<unit>/ and runs it on a
 * single thread. It calls back here to transmit, to answer devctls and to
 * handle "interrupts". A USB adapter has no interrupt line, so frames
 * arrive on libusbdi threads instead. They are parked in a ring and the
 * resource-manager thread is woken with the same pulse libcan would get
 * from an interrupt (see wake()). All libcan queues are therefore touched
 * from the resource-manager thread only, as the DDK requires.
 */
#include <errno.h>
#include <fcntl.h>
#include <hw/libcan.h>
#include <pthread.h>
#include <secpol/ids.h>
#include <secpol/secpol.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/neutrino.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "driver.h"
#include "frame_ring.h"
#include "log.h"
#include "mid.h"
#include "transport.h"

#define PULSE_CODE_EVENT (_PULSE_CODE_MINAVAIL + 1)
#define RX_RING_FRAMES   256u

typedef struct driver driver_t;

/* One mailbox: a /dev/can<unit>/rx<n> or tx<n> device. cdev must stay first. */
typedef struct can_node {
    CANDEV    cdev;
    driver_t *drv;
    uint32_t  mid;
    uint32_t  mfilter;
    canmsg_t *held; /* TX only: dequeued but not yet accepted by the transport */
} can_node_t;

struct driver {
    options_t        opt;
    can_drvr_funcs_t funcs;
    can_node_t      *rx;
    can_node_t      *tx;
    transport_t     *tp;
    int              iid; /* id returned by can_resmgr_attach_intr() */

    frame_ring_t rx_ring;  /* frames from the transport, any thread */
    atomic_int   tx_kick;  /* transport can take frames again */
    atomic_int   link_up;
    unsigned     tx_scan;  /* next TX mailbox to hand to libcan */

    /* Waking the resource-manager thread. */
    atomic_int      wake_pending;
    pthread_mutex_t wake_lock;
    int             wake_coid; /* connection to libcan's channel, -1 until open */
    int             wake_deferred;
    pthread_t       wake_thread;
    int             wake_thread_started;

    /* Touched from the resource-manager thread only. */
    /* can_dcmd.h reuses the name CAN_DEVCTL_ERROR for a devctl command
     * macro, so the struct tags are spelled out. */
    struct can_devctl_stats stats;
    struct can_devctl_error last_error;
    uint32_t                ts_delta;
    uint32_t                tx_dropped;
};

static uint32_t now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)((uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u);
}

static int is_rx(const can_node_t *node) { return node->cdev.devtype == CANDEV_TYPE_RX; }

/* --- waking the resource-manager thread ---------------------------------- */

static void send_wake_pulse(driver_t *d) {
    struct sched_param sp;
    int                policy;

    if (pthread_getschedparam(pthread_self(), &policy, &sp) != 0) sp.sched_priority = 10;
    if (MsgSendPulse(d->wake_coid, sp.sched_priority, PULSE_CODE_EVENT, 0) == -1) {
        /* Let the next event try again instead of waiting on a lost pulse. */
        atomic_store(&d->wake_pending, 0);
    }
}

/*
 * Asks libcan to run event_cb() on the resource-manager thread. Safe from
 * any thread. One pulse covers any number of queued events.
 */
static void wake(driver_t *d) {
    if (atomic_exchange(&d->wake_pending, 1)) return;
    pthread_mutex_lock(&d->wake_lock);
    if (d->wake_coid >= 0) {
        send_wake_pulse(d);
    } else {
        d->wake_deferred = 1;
    }
    pthread_mutex_unlock(&d->wake_lock);
}

/*
 * libcan does not expose its channel, but any file descriptor opened on one
 * of its devices is a connection to that channel, and pulses can be sent
 * over it. The open() has to come from another thread because the resource
 * manager must be running to answer it.
 */
static void *wake_thread_main(void *arg) {
    driver_t *d = arg;
    char      path[64];
    int       fd = -1;

    snprintf(path, sizeof(path), "/dev/can%u/rx0", d->opt.unit);
    for (int attempt = 0; attempt < 500; attempt++) {
        fd = open(path, O_RDONLY | O_CLOEXEC);
        if (fd != -1 || (errno != ENOENT && errno != EAGAIN)) break;
        usleep(10 * 1000);
    }
    if (fd == -1) {
        LOGE("cannot open %s to deliver events: %s", path, strerror(errno));
        return NULL;
    }
    pthread_mutex_lock(&d->wake_lock);
    d->wake_coid = fd;
    if (d->wake_deferred) {
        d->wake_deferred = 0;
        send_wake_pulse(d);
    }
    pthread_mutex_unlock(&d->wake_lock);
    return NULL;
}

/* --- transport events (any thread) --------------------------------------- */

static void on_rx(void *ctx, const gcan_frame_t *frame) {
    driver_t    *d = ctx;
    gcan_frame_t stamped = *frame;

    if (stamped.ts_us == 0) stamped.ts_us = now_us();
    frame_ring_push(&d->rx_ring, &stamped);
    wake(d);
}

static void on_tx_ready(void *ctx) {
    driver_t *d = ctx;

    atomic_store(&d->tx_kick, 1);
    wake(d);
}

static void on_link(void *ctx, int up) {
    driver_t *d = ctx;

    atomic_store(&d->link_up, up);
}

/* --- libcan callbacks (resource-manager thread) -------------------------- */

static void frame_from_msg(const can_node_t *node, const CAN_MSG *msg, gcan_frame_t *frame) {
    int      extended = msg->ext.is_extended_mid != 0;
    uint32_t mid = msg->mid;

    memset(frame, 0, sizeof(*frame));
    if (mid == CAN_MSG_MID_UNKNOWN) {
        /* write() was used: the frame takes the mailbox's identifier */
        mid = node->mid;
        extended = node->drv->opt.mid_extended;
    }
    frame->id = mid_to_id(mid, extended);
    if (extended) frame->flags |= GCAN_FLAG_EFF;
    if (msg->ext.is_remote_frame) frame->flags |= GCAN_FLAG_RTR;
    frame->len = msg->len > GCAN_MAX_DLEN ? GCAN_MAX_DLEN : msg->len;
    memcpy(frame->data, msg->dat, frame->len);
}

/* libcan has messages for this TX mailbox: pass on as many as the transport takes. */
static void transmit_cb(CANDEV *cdev) {
    can_node_t *node = (can_node_t *)cdev;
    driver_t   *d;

    if (cdev == NULL) return;
    d = node->drv;

    for (;;) {
        gcan_frame_t frame;
        canmsg_t    *msg = node->held;
        int          rc;

        node->held = NULL;
        if (msg == NULL) msg = canmsg_dequeue_element(cdev->msg_queue);
        if (msg == NULL) return;

        frame_from_msg(node, &msg->cmsg, &frame);
        rc = d->tp->send(d->tp, &frame);
        if (rc == EAGAIN) {
            /* Adapter is full. on_tx_ready() brings us back here. */
            node->held = msg;
            return;
        }
        canmsg_queue_element(cdev->free_queue, msg);
        if (rc == EOK) {
            d->stats.transmitted_frames++;
        } else {
            if (d->tx_dropped++ == 0) LOGW("transmit: frame dropped: %s", strerror(rc));
        }
    }
}

static int fail(int error) {
    errno = error;
    return -1;
}

static void fill_info(driver_t *d, const can_node_t *node, CAN_DEVCTL_INFO *info) {
    transport_info_t ti;

    d->tp->get_info(d->tp, &ti);
    memset(info, 0, sizeof(*info));
    memcpy(info->description, ti.description, sizeof(info->description));
    info->description[sizeof(info->description) - 1] = '\0';
    info->msgq_size = d->opt.msgq_size;
    info->waitq_size = d->opt.waitq_size;
    info->mode = node->cdev.mode;
    info->num_tx_mboxes = d->opt.num_tx;
    info->num_rx_mboxes = d->opt.num_rx;
    info->loopback_internal = (d->opt.transport == TRANSPORT_LOOPBACK || d->opt.hw_loopback) ? 1u : 0u;
    info->silent = d->opt.listen_only ? 1u : 0u;
    if (ti.have_timing) {
        info->bit_rate = ti.timing.bitrate;
        info->bit_rate_prescaler = (uint16_t)ti.timing.brp;
        info->sync_jump_width = (uint8_t)ti.timing.sjw;
        info->time_segment_1 = (uint8_t)(ti.timing.prop_seg + ti.timing.phase_seg1);
        info->time_segment_2 = (uint8_t)ti.timing.phase_seg2;
    }
}

static int set_timing(driver_t *d, const CAN_DEVCTL_TIMING *timing) {
    transport_info_t ti;
    bt_t             bt;
    int              rc;

    d->tp->get_info(d->tp, &ti);
    /* The adapter's CAN clock is fixed; a different one cannot be honoured. */
    if (timing->ref_clock_freq != 0 && (!ti.have_timing || timing->ref_clock_freq != ti.limits.fclk)) return EINVAL;

    memset(&bt, 0, sizeof(bt));
    bt.brp = timing->bit_rate_prescaler;
    bt.sjw = timing->sync_jump_width;
    bt.prop_seg = timing->time_segment_1 / 2u;
    bt.phase_seg1 = timing->time_segment_1 - bt.prop_seg;
    bt.phase_seg2 = timing->time_segment_2;
    rc = d->tp->set_timing(d->tp, &bt);
    if (rc == EOK) LOGN("bit timing changed through devctl (brp=%u tseg1=%u tseg2=%u sjw=%u)", bt.brp,
                        (unsigned)timing->time_segment_1, bt.phase_seg2, bt.sjw);
    return rc;
}

/*
 * Return convention set by libcan: 0 = done, no reply data; >0 = number of
 * reply bytes written to the payload; -1 with errno ENOTSUP = let libcan
 * handle it (frame read/write); -1 with another errno = fail the devctl.
 */
static int devctl_cb(CANDEV *cdev, io_devctl_t *msg) {
    can_node_t    *node = (can_node_t *)cdev;
    driver_t      *d;
    CAN_DCMD_DATA *data;

    if (cdev == NULL || msg == NULL) return fail(EINVAL);
    d = node->drv;
    data = _IO_INPUT_PAYLOAD(msg);

    switch (msg->i.dcmd) {
        case CAN_DEVCTL_SET_MID:
            /* In raw mode the single RX mailbox takes every identifier. */
            if (cdev->mode == CANDEV_MODE_RAW_FRAME && is_rx(node)) return fail(EINVAL);
            node->mid = data->mid & (d->opt.mid_extended ? MID_EID_MASK : MID_SID_MASK);
            return 0;
        case CAN_DEVCTL_GET_MID:
            data->mid = node->mid;
            return (int)sizeof(data->mid);
        case CAN_DEVCTL_SET_MFILTER:
            if (!is_rx(node) || cdev->mode == CANDEV_MODE_RAW_FRAME) return fail(EINVAL);
            node->mfilter = data->mfilter;
            return 0;
        case CAN_DEVCTL_GET_MFILTER:
            if (!is_rx(node)) return fail(EINVAL);
            data->mfilter = node->mfilter;
            return (int)sizeof(data->mfilter);

        case CAN_DEVCTL_SET_TIMESTAMP:
            d->ts_delta = data->timestamp - now_us();
            return 0;
        case CAN_DEVCTL_GET_TIMESTAMP:
            data->timestamp = now_us() + d->ts_delta;
            return (int)sizeof(data->timestamp);

        case CAN_DEVCTL_READ_CANMSG_EXT:
        case CAN_DEVCTL_RX_FRAME_RAW_BLOCK:
        case CAN_DEVCTL_RX_FRAME_RAW_NOBLOCK:
            if (!is_rx(node)) return fail(EINVAL);
            return fail(ENOTSUP); /* libcan serves the frame from msg_queue */

        case CAN_DEVCTL_WRITE_CANMSG_EXT:
        case CAN_DEVCTL_TX_FRAME_RAW:
            if (is_rx(node)) return fail(EINVAL);
            if (data->canmsg.len > CAN_MSG_DATA_MAX_CAN) return fail(EMSGSIZE);
            if (d->opt.listen_only) return fail(EROFS);
            return fail(ENOTSUP); /* libcan queues it and calls transmit_cb() */

        case CAN_DEVCTL_GET_STATS: {
            transport_info_t ti;
            d->tp->get_info(d->tp, &ti);
            data->stats = d->stats;
            data->stats.total_frame_errors += ti.tx_errors;
            return (int)sizeof(data->stats);
        }
        case CAN_DEVCTL_GET_INFO:
            fill_info(d, node, &data->info);
            return (int)sizeof(data->info);
        case CAN_DEVCTL_SET_TIMING: {
            int rc = set_timing(d, &data->timing);
            return rc == EOK ? 0 : fail(rc);
        }
        case CAN_DEVCTL_ERROR:
            /* drvr1: last error class, drvr2: controller detail,
             * drvr3: protocol detail, drvr4: frames dropped on transmit */
            data->error = d->last_error;
            data->error.drvr4 = d->tx_dropped;
            return (int)sizeof(data->error);

        case CAN_DEVCTL_DEBUG_INFO:
        case CAN_DEVCTL_DEBUG_INFO2:
            LOGN("unit %u: link %s, rx %u tx %u frames, %u rx overflow, %u tx dropped", d->opt.unit,
                 atomic_load(&d->link_up) ? "up" : "down", d->stats.received_frames, d->stats.transmitted_frames,
                 d->stats.sw_receive_q_full, d->tx_dropped);
            return 0;

        default:
            return fail(ENOTSUP);
    }
}

/* An error report from the controller: keep score for GET_STATS and ERROR. */
static void account_error(driver_t *d, const gcan_frame_t *f) {
    d->stats.total_frame_errors++;
    d->last_error.drvr1 = f->id;
    d->last_error.drvr2 = f->data[1];
    d->last_error.drvr3 = f->data[2];

    if (f->id & GCAN_ERR_ACK) d->stats.missing_ack++;
    if (f->id & GCAN_ERR_BUSOFF) {
        d->stats.bus_off_state_count++;
        LOGW("controller went bus-off");
    }
    if (f->id & GCAN_ERR_CRTL) {
        if (f->data[1] & GCAN_ERR_CRTL_RX_OVERFLOW) d->stats.hw_receive_overflows++;
        if (f->data[1] & (GCAN_ERR_CRTL_RX_WARNING | GCAN_ERR_CRTL_TX_WARNING)) d->stats.error_warning_state_count++;
        if (f->data[1] & (GCAN_ERR_CRTL_RX_PASSIVE | GCAN_ERR_CRTL_TX_PASSIVE)) d->stats.error_passive_state_count++;
    }
    if (f->id & GCAN_ERR_PROT) {
        if (f->data[2] & GCAN_ERR_PROT_STUFF) d->stats.stuff_errors++;
        if (f->data[2] & GCAN_ERR_PROT_FORM) d->stats.form_errors++;
        if (f->data[2] & GCAN_ERR_PROT_BIT0) d->stats.dom_bit_recess_errors++;
        if (f->data[2] & GCAN_ERR_PROT_BIT1) d->stats.recess_bit_dom_errors++;
    }
}

/* Picks the RX mailbox for a frame, or NULL if no mailbox accepts it. */
static can_node_t *route(driver_t *d, const gcan_frame_t *f, uint32_t frame_mid) {
    int extended = (f->flags & GCAN_FLAG_EFF) != 0;

    if (d->opt.mode == CANDEV_MODE_RAW_FRAME) return &d->rx[0];
    if (extended != (d->opt.mid_extended != 0)) return NULL;
    for (unsigned i = 0; i < d->opt.num_rx; i++) {
        if (mid_accepts(d->rx[i].mid, d->rx[i].mfilter, frame_mid)) return &d->rx[i];
    }
    return NULL;
}

static void deliver(driver_t *d, can_node_t *node, const gcan_frame_t *f, uint32_t frame_mid) {
    canmsg_t *msg = canmsg_dequeue_element(node->cdev.free_queue);

    if (msg == NULL) {
        /* No client is reading fast enough: the oldest frame makes room. */
        msg = canmsg_dequeue_element(node->cdev.msg_queue);
        if (msg == NULL) return;
        d->stats.sw_receive_q_full++;
    }
    memset(&msg->cmsg, 0, sizeof(msg->cmsg));
    msg->cmsg.mid = frame_mid;
    msg->cmsg.ext.is_extended_mid = (f->flags & GCAN_FLAG_EFF) ? 1u : 0u;
    msg->cmsg.ext.is_remote_frame = (f->flags & GCAN_FLAG_RTR) ? 1u : 0u;
    msg->cmsg.ext.timestamp = f->ts_us + d->ts_delta;
    msg->cmsg.len = f->len;
    memcpy(msg->cmsg.dat, f->data, f->len);
    canmsg_queue_element(node->cdev.msg_queue, msg);
    d->stats.received_frames++;
}

/*
 * Runs when the wake pulse arrives. libcan calls it again and again until
 * it returns NULL: each returned RX mailbox has one new frame (libcan then
 * unblocks a waiting client), each returned TX mailbox gets transmit_cb().
 */
static CANDEV *event_cb(void *const hdl, const int code) {
    driver_t    *d = hdl;
    gcan_frame_t f;

    if (code != PULSE_CODE_EVENT) return NULL;

    /* Cleared before looking at the queues, so an event that arrives from
     * here on raises a new pulse and is never lost. */
    atomic_store(&d->wake_pending, 0);
    d->stats.total_interrupts++;
    d->stats.sw_receive_q_full += frame_ring_take_dropped(&d->rx_ring);

    while (frame_ring_pop(&d->rx_ring, &f)) {
        can_node_t *node;
        uint32_t    frame_mid;

        if (f.flags & GCAN_FLAG_ERR) {
            account_error(d, &f);
            continue;
        }
        frame_mid = mid_from_id(f.id, (f.flags & GCAN_FLAG_EFF) != 0);
        node = route(d, &f, frame_mid);
        if (node == NULL) continue;
        deliver(d, node, &f, frame_mid);
        d->stats.rx_interrupts++;
        return &node->cdev;
    }

    if (atomic_exchange(&d->tx_kick, 0)) {
        d->tx_scan = 0;
        d->stats.tx_interrupts++;
    }
    if (d->tx_scan < d->opt.num_tx) return &d->tx[d->tx_scan++].cdev;
    return NULL;
}

/* --- start-up and shutdown ----------------------------------------------- */

static int init_nodes(driver_t *d) {
    CANDEV_INIT init;
    unsigned    total = d->opt.num_rx + d->opt.num_tx;
    can_node_t *nodes = calloc(total, sizeof(*nodes));

    if (nodes == NULL) return ENOMEM;
    d->rx = nodes;
    d->tx = nodes + d->opt.num_rx;

    memset(&init, 0, sizeof(init));
    init.can_unit = (int)d->opt.unit;
    init.mode = d->opt.mode;
    init.msgq_size = d->opt.msgq_size;
    init.waitq_size = d->opt.waitq_size;

    for (unsigned i = 0; i < total; i++) {
        can_node_t *node = &nodes[i];

        /* Mailboxes are numbered like the reference driver: rx first, then tx. */
        init.dev_unit = (int)i;
        init.devtype = i < d->opt.num_rx ? CANDEV_TYPE_RX : CANDEV_TYPE_TX;
        if (can_resmgr_init_device(&node->cdev, &init) != 0) {
            LOGE("cannot initialise mailbox %u", i);
            return EIO;
        }
        node->drv = d;
        node->cdev.cflags |= CANDEV_CFLAG_CAN;
        node->mid = mid_from_id(i, d->opt.mid_extended);
        node->mfilter = d->opt.mode == CANDEV_MODE_RAW_FRAME ? 0u : UINT32_MAX;
    }
    return EOK;
}

/* Gives up root. The devices keep working because their owner follows. */
static int drop_privileges(driver_t *d) {
    unsigned total = d->opt.num_rx + d->opt.num_tx;

    /* Enter the type a security policy assigns to this driver, if one is loaded. */
    if (secpol_transition_type(NULL, NULL, 0) != 0) {
        LOGI("no security policy type transition: %s", strerror(errno));
    }
    if (d->opt.user != NULL) {
        if (set_ids_from_arg(d->opt.user) == -1) {
            int rc = errno;
            LOGE("cannot switch to user '%s': %s", d->opt.user, strerror(rc));
            return rc;
        }
        LOGN("running as uid %d gid %d", (int)geteuid(), (int)getegid());
    }
    for (unsigned i = 0; i < total; i++) {
        d->rx[i].cdev.attr.uid = geteuid();
        d->rx[i].cdev.attr.gid = getegid();
        /* canctl opens mailboxes read-write, whatever their direction. */
        d->rx[i].cdev.attr.mode |= S_IRUSR | S_IWUSR | S_IRGRP | S_IWGRP;
    }
    return EOK;
}

int driver_run(const options_t *opt) {
    static driver_t          drv; /* libcan keeps pointers into it until fini */
    driver_t                *d = &drv;
    static const transport_events_t events = {.rx = on_rx, .tx_ready = on_tx_ready, .link = on_link};
    transport_cfg_t          cfg;
    unsigned                 total;
    int                      rc;

    memset(d, 0, sizeof(*d));
    d->opt = *opt;
    d->iid = -1;
    d->wake_coid = -1;
    d->tx_scan = opt->num_tx;
    total = opt->num_rx + opt->num_tx;

    rc = frame_ring_init(&d->rx_ring, RX_RING_FRAMES);
    if (rc != 0) return rc;
    pthread_mutex_init(&d->wake_lock, NULL);

    memset(&cfg, 0, sizeof(cfg));
    cfg.bitrate = opt->bitrate;
    cfg.sample_point = opt->sample_point;
    cfg.listen_only = opt->listen_only;
    cfg.hw_loopback = opt->hw_loopback;
    cfg.channel = opt->channel;
    cfg.usb_vid = opt->usb_vid;
    cfg.usb_pid = opt->usb_pid;
    d->tp = opt->transport == TRANSPORT_LOOPBACK ? transport_loopback_create(&cfg, &events, d)
                                                 : transport_gsusb_create(&cfg, &events, d);
    if (d->tp == NULL) {
        rc = errno;
        LOGE("cannot create the %s transport: %s", opt->transport == TRANSPORT_LOOPBACK ? "loopback" : "gsusb",
             strerror(rc));
        goto out_ring;
    }

    d->funcs.transmit = transmit_cb;
    d->funcs.devctl = devctl_cb;
    d->funcs.event_handler = event_cb;
    if (can_resmgr_init(&d->funcs, opt->verbosity) != 0) {
        LOGE("can_resmgr_init failed");
        rc = EIO;
        goto out_transport;
    }
    rc = init_nodes(d);
    if (rc != EOK) goto out_resmgr;
    for (unsigned i = 0; i < total; i++) {
        if (can_resmgr_create_device(&d->rx[i].cdev) != 0) {
            LOGE("cannot create /dev/can%u mailbox %u (is another driver using unit %u?)", opt->unit, i, opt->unit);
            rc = EBUSY;
            goto out_resmgr;
        }
    }

    /*
     * Register the event pulse with libcan. _NTO_INTR_SPARE is the kernel's
     * placeholder interrupt that never fires, so the pulse only ever comes
     * from wake().
     */
    d->iid = can_resmgr_attach_intr(d, (int)_NTO_INTR_SPARE, PULSE_CODE_EVENT);
    if (d->iid == -1) {
        rc = errno;
        LOGE("cannot register the event pulse with libcan: %s", strerror(rc));
        goto out_devices;
    }

    rc = d->tp->start(d->tp);
    if (rc != EOK) goto out_intr;
    rc = drop_privileges(d);
    if (rc != EOK) goto out_intr;

    rc = pthread_create(&d->wake_thread, NULL, wake_thread_main, d);
    if (rc != 0) {
        LOGE("cannot start the event thread: %s", strerror(rc));
        goto out_intr;
    }
    d->wake_thread_started = 1;

    LOGN("can-gsusb started: /dev/can%u, %s transport, %s mode, %u rx / %u tx mailboxes, %u bit/s", opt->unit,
         d->tp->name, opt->mode == CANDEV_MODE_RAW_FRAME ? "raw" : "io", opt->num_rx, opt->num_tx, opt->bitrate);

    can_resmgr_start(); /* returns on SIGTERM */
    LOGN("can-gsusb stopping");
    rc = EOK;

out_intr:
    can_resmgr_detach_intr(d->iid, PULSE_CODE_EVENT);
out_devices:
    for (unsigned i = 0; i < total; i++) can_resmgr_destroy_device(&d->rx[i].cdev);
out_resmgr:
    can_resmgr_fini();
    if (d->wake_thread_started) {
        /* The resource manager is gone, so a pending open() has returned. */
        pthread_join(d->wake_thread, NULL);
        if (d->wake_coid >= 0) close(d->wake_coid);
    }
out_transport:
    d->tp->destroy(d->tp);
    free(d->rx);
out_ring:
    pthread_mutex_destroy(&d->wake_lock);
    frame_ring_destroy(&d->rx_ring);
    return rc;
}
