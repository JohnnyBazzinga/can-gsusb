/*
 * Copyright 2026 can-gsusb contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * Virtual CAN bus between driver instances, with no hardware behind it.
 *
 * Every driver started with `-t vbus` is a node on one virtual bus: a frame
 * sent through one instance is received by all the others, and not by the
 * sender, as on a real bus. Two instances (`-u 0` and `-u 1`) give two CAN
 * interfaces wired to each other, which is enough to run both ends of a
 * protocol on a virtual machine.
 *
 * The bus is built on QNX message passing. Each instance attaches the name
 * can-gsusb-vbus-<unit> and receives frames as messages on that channel; to
 * transmit, it sends the frame to the names of the other units. Sending is
 * done by a thread of its own with a time limit per peer, so a peer that
 * stops receiving cannot block the driver, and the queue in front of that
 * thread gives the core the same EAGAIN / tx_ready flow control a real
 * adapter has.
 */
#include <errno.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/dispatch.h>
#include <sys/iomsg.h>
#include <sys/neutrino.h>
#include <time.h>

#include "log.h"
#include "transport.h"

#define VBUS_MAX_UNITS     8u
#define VBUS_TX_QUEUE      32u
#define VBUS_SEND_LIMIT_NS 50000000ull  /* give up on a peer after 50 ms */
#define VBUS_RETRY_NS      100000000ull /* look again for an absent peer */

/* Private message type, above the range the system uses. */
#define VBUS_MSG_FRAME (_IO_MAX + 0x2c)
#define VBUS_MAGIC     0x73756276u /* "vbus" */
#define VBUS_PULSE_QUIT (_PULSE_CODE_MINAVAIL + 1)

typedef struct vbus_msg {
    uint16_t     type; /* VBUS_MSG_FRAME */
    uint16_t     subtype;
    uint32_t     magic;
    gcan_frame_t frame;
} vbus_msg_t;

typedef union vbus_rx_buf {
    uint16_t       type;
    struct _pulse  pulse;
    vbus_msg_t     msg;
    char           space[256]; /* room for the connect message of name_open() */
} vbus_rx_buf_t;

typedef struct vbus {
    transport_t        base;
    transport_events_t ev;
    void              *ctx;
    unsigned           unit;
    bt_t               timing;
    int                listen_only;

    name_attach_t *attach;
    int            self_coid; /* to wake the receive thread at shutdown */
    pthread_t      rx_thread, tx_thread;
    int            rx_running, tx_running;

    pthread_mutex_t lock;
    pthread_cond_t  wake;
    gcan_frame_t    queue[VBUS_TX_QUEUE];
    unsigned        head, count;
    int             want_ready; /* send() returned EAGAIN */
    int             stop;
    uint32_t        tx_errors;

    /* Used by the transmit thread only. */
    int      peer_coid[VBUS_MAX_UNITS];
    uint64_t peer_retry_at[VBUS_MAX_UNITS];
} vbus_t;

static uint64_t now_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

static void peer_name(char *out, size_t size, unsigned unit) { snprintf(out, size, "can-gsusb-vbus-%u", unit); }

/* --- receive -------------------------------------------------------------- */

static void *rx_main(void *arg) {
    vbus_t       *vb = arg;
    vbus_rx_buf_t buf;

    for (;;) {
        struct _msg_info info;
        rcvid_t          rcvid = MsgReceive(vb->attach->chid, &buf, sizeof(buf), &info);

        if (rcvid == -1) {
            if (errno == EINTR) continue;
            LOGE("vbus: receive failed: %s", strerror(errno));
            break;
        }
        if (rcvid == 0) {
            if (buf.pulse.code == VBUS_PULSE_QUIT) break;
            if (buf.pulse.code == _PULSE_CODE_DISCONNECT) ConnectDetach(buf.pulse.scoid);
            continue;
        }
        if (buf.type == _IO_CONNECT) {
            MsgReply(rcvid, EOK, NULL, 0); /* a peer's name_open() */
            continue;
        }
        if (buf.type == VBUS_MSG_FRAME && info.msglen >= (ssize_t)sizeof(vbus_msg_t) && buf.msg.magic == VBUS_MAGIC &&
            buf.msg.frame.len <= GCAN_MAX_DLEN) {
            gcan_frame_t frame = buf.msg.frame;

            MsgReply(rcvid, EOK, NULL, 0);
            frame.ts_us = (uint32_t)(now_ns() / 1000u);
            vb->ev.rx(vb->ctx, &frame);
            continue;
        }
        MsgError(rcvid, ENOSYS);
    }
    return NULL;
}

/* --- transmit ------------------------------------------------------------- */

static void drop_peer(vbus_t *vb, unsigned unit) {
    name_close(vb->peer_coid[unit]);
    vb->peer_coid[unit] = -1;
}

/* Returns 1 if the peer is connected, looking for it first if allowed. */
static int connect_peer(vbus_t *vb, unsigned unit, int ignore_retry_time) {
    char name[32];

    if (vb->peer_coid[unit] != -1) return 1;
    if (!ignore_retry_time && now_ns() < vb->peer_retry_at[unit]) return 0;
    peer_name(name, sizeof(name), unit);
    vb->peer_coid[unit] = name_open(name, 0);
    if (vb->peer_coid[unit] == -1) {
        vb->peer_retry_at[unit] = now_ns() + VBUS_RETRY_NS;
        return 0;
    }
    LOGI("vbus: connected to unit %u", unit);
    return 1;
}

static void deliver(vbus_t *vb, const gcan_frame_t *frame) {
    vbus_msg_t msg = {.type = VBUS_MSG_FRAME, .subtype = 0, .magic = VBUS_MAGIC, .frame = *frame};

    for (unsigned unit = 0; unit < VBUS_MAX_UNITS; unit++) {
        if (unit == vb->unit) continue;
        /*
         * A connection to a peer that has been restarted fails on first
         * use. The new instance may already be there, so look for it once
         * straight away instead of losing this frame to it.
         */
        for (int attempt = 0; attempt < 2; attempt++) {
            uint64_t limit = VBUS_SEND_LIMIT_NS;
            int      err;

            if (!connect_peer(vb, unit, attempt > 0)) break;
            TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_SEND | _NTO_TIMEOUT_REPLY, NULL, &limit, NULL);
            if (MsgSend(vb->peer_coid[unit], &msg, sizeof(msg), NULL, 0) != -1) break;
            err = errno;
            LOGI("vbus: lost unit %u (%s)", unit, strerror(err));
            drop_peer(vb, unit);
            if (err == ETIMEDOUT || attempt > 0) {
                /* Stuck, or failing again: leave it alone for a while. */
                vb->peer_retry_at[unit] = now_ns() + VBUS_RETRY_NS;
                pthread_mutex_lock(&vb->lock);
                vb->tx_errors++;
                pthread_mutex_unlock(&vb->lock);
                break;
            }
        }
    }
}

static void *tx_main(void *arg) {
    vbus_t *vb = arg;

    pthread_mutex_lock(&vb->lock);
    for (;;) {
        gcan_frame_t frame;
        int          ready;

        while (vb->count == 0 && !vb->stop) pthread_cond_wait(&vb->wake, &vb->lock);
        if (vb->stop) break;
        frame = vb->queue[vb->head];
        vb->head = (vb->head + 1) % VBUS_TX_QUEUE;
        vb->count--;
        ready = vb->want_ready;
        vb->want_ready = 0;
        pthread_mutex_unlock(&vb->lock);

        deliver(vb, &frame);
        if (ready) vb->ev.tx_ready(vb->ctx);

        pthread_mutex_lock(&vb->lock);
    }
    pthread_mutex_unlock(&vb->lock);
    return NULL;
}

/* --- transport interface -------------------------------------------------- */

static int vbus_start(transport_t *t) {
    vbus_t *vb = (vbus_t *)t;
    char    name[32];
    int     rc;

    peer_name(name, sizeof(name), vb->unit);
    vb->attach = name_attach(NULL, name, 0);
    if (vb->attach == NULL) {
        rc = errno;
        LOGE("vbus: cannot attach the name %s: %s%s", name, strerror(rc),
             rc == EEXIST ? " (is another driver using this unit?)" : "");
        return rc;
    }
    vb->self_coid = ConnectAttach(0, 0, vb->attach->chid, _NTO_SIDE_CHANNEL, 0);
    if (vb->self_coid == -1) return errno;

    rc = pthread_create(&vb->rx_thread, NULL, rx_main, vb);
    if (rc != 0) return rc;
    vb->rx_running = 1;
    rc = pthread_create(&vb->tx_thread, NULL, tx_main, vb);
    if (rc != 0) return rc;
    vb->tx_running = 1;

    vb->ev.link(vb->ctx, 1);
    return EOK;
}

static int vbus_send(transport_t *t, const gcan_frame_t *frame) {
    vbus_t *vb = (vbus_t *)t;
    int     rc = EOK;

    if (!vb->tx_running) return ENETDOWN;
    /* A listen-only node never drives the bus. */
    if (vb->listen_only) return EOK;

    pthread_mutex_lock(&vb->lock);
    if (vb->count == VBUS_TX_QUEUE) {
        vb->want_ready = 1;
        rc = EAGAIN;
    } else {
        vb->queue[(vb->head + vb->count) % VBUS_TX_QUEUE] = *frame;
        vb->count++;
        pthread_cond_signal(&vb->wake);
    }
    pthread_mutex_unlock(&vb->lock);
    return rc;
}

static int vbus_set_timing(transport_t *t, const bt_t *bt) {
    vbus_t *vb = (vbus_t *)t;
    bt_t    checked = *bt;

    if (bt_validate(transport_virtual_limits(), &checked) != 0) return EINVAL;
    vb->timing = checked;
    return EOK;
}

static void vbus_get_info(transport_t *t, transport_info_t *info) {
    vbus_t *vb = (vbus_t *)t;

    memset(info, 0, sizeof(*info));
    snprintf(info->description, sizeof(info->description), "can-gsusb virtual bus, node %u", vb->unit);
    info->link_up = vb->tx_running;
    info->have_timing = 1;
    info->limits = *transport_virtual_limits();
    info->timing = vb->timing;
    pthread_mutex_lock(&vb->lock);
    info->tx_errors = vb->tx_errors;
    pthread_mutex_unlock(&vb->lock);
}

static void vbus_destroy(transport_t *t) {
    vbus_t *vb = (vbus_t *)t;

    if (vb->tx_running) {
        pthread_mutex_lock(&vb->lock);
        vb->stop = 1;
        pthread_cond_signal(&vb->wake);
        pthread_mutex_unlock(&vb->lock);
        pthread_join(vb->tx_thread, NULL);
    }
    if (vb->rx_running) {
        MsgSendPulse(vb->self_coid, -1, VBUS_PULSE_QUIT, 0);
        pthread_join(vb->rx_thread, NULL);
    }
    for (unsigned unit = 0; unit < VBUS_MAX_UNITS; unit++) {
        if (vb->peer_coid[unit] != -1) name_close(vb->peer_coid[unit]);
    }
    if (vb->self_coid != -1) ConnectDetach(vb->self_coid);
    if (vb->attach != NULL) name_detach(vb->attach, 0);
    pthread_cond_destroy(&vb->wake);
    pthread_mutex_destroy(&vb->lock);
    free(vb);
}

transport_t *transport_vbus_create(const transport_cfg_t *cfg, const transport_events_t *ev, void *ctx) {
    vbus_t *vb;

    if (cfg->unit >= VBUS_MAX_UNITS) {
        LOGE("vbus: the virtual bus has units 0 to %u", VBUS_MAX_UNITS - 1);
        errno = EINVAL;
        return NULL;
    }
    vb = calloc(1, sizeof(*vb));
    if (vb == NULL) {
        errno = ENOMEM;
        return NULL;
    }
    if (bt_calc(transport_virtual_limits(), cfg->bitrate, cfg->sample_point, &vb->timing) != 0) {
        free(vb);
        errno = EINVAL;
        return NULL;
    }
    vb->base.name = "vbus";
    vb->base.start = vbus_start;
    vb->base.send = vbus_send;
    vb->base.set_timing = vbus_set_timing;
    vb->base.get_info = vbus_get_info;
    vb->base.destroy = vbus_destroy;
    vb->ev = *ev;
    vb->ctx = ctx;
    vb->unit = cfg->unit;
    vb->listen_only = cfg->listen_only;
    vb->self_coid = -1;
    for (unsigned unit = 0; unit < VBUS_MAX_UNITS; unit++) vb->peer_coid[unit] = -1;
    pthread_mutex_init(&vb->lock, NULL);
    pthread_cond_init(&vb->wake, NULL);
    return &vb->base;
}
