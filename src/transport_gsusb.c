/*
 * Copyright 2026 can-gsusb contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * Transport for candleLight-compatible USB-CAN adapters (gs_usb protocol),
 * as a client of the QNX USB stack (io-usb-otg) through libusbdi.
 *
 * Threads: insertion, removal and URB completion callbacks run on libusbdi
 * threads; send() and set_timing() are called from the libcan resource
 * manager thread. `lock` protects everything in gsusb_t that they share.
 *
 * Flow control: the adapter returns every transmitted frame on the bulk IN
 * endpoint once it has gone out on the bus, tagged with the echo id the
 * host chose. A TX slot is busy from send() until that echo arrives, which
 * bounds the number of frames queued inside the adapter.
 */
#include <errno.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/usb100.h>
#include <sys/usbdi.h>

#include "gsusb_proto.h"
#include "log.h"
#include "transport.h"

#define GSUSB_RX_URBS       4u
#define GSUSB_TX_SLOTS      8u
#define GSUSB_RX_BUF_LEN    64u   /* one full-speed bulk packet */
#define GSUSB_CTRL_BUF_LEN  64u
#define GSUSB_CTRL_TIMEOUT  1000u /* ms */
#define GSUSB_MAX_RX_ERRORS 8u    /* consecutive failures before giving up on an URB */

typedef struct gsusb gsusb_t;

typedef struct gsusb_rx {
    gsusb_t         *gs;
    struct usbd_urb *urb;
    uint8_t         *buf;
    unsigned         errors;
} gsusb_rx_t;

typedef struct gsusb_tx {
    gsusb_t         *gs;
    struct usbd_urb *urb;
    uint8_t         *buf;
    int              busy;
} gsusb_tx_t;

struct gsusb {
    transport_t        base;
    transport_events_t ev;
    void              *ctx;
    transport_cfg_t    cfg;

    pthread_mutex_t         lock;
    struct usbd_connection *conn;
    struct usbd_device     *dev; /* NULL while no adapter is attached */
    usbd_device_instance_t  inst;
    struct usbd_pipe       *ep0;
    struct usbd_pipe       *ep_in;
    struct usbd_pipe       *ep_out;
    struct usbd_urb        *ctrl_urb;
    uint8_t                *ctrl_buf;
    uint8_t                 iface;
    int                     up; /* controller started and on the bus */
    gsusb_rx_t              rx[GSUSB_RX_URBS];
    gsusb_tx_t              tx[GSUSB_TX_SLOTS];

    gsusb_device_config_t dev_cfg;
    gsusb_bt_const_t      btc;
    bt_t                  timing;
    int                   have_timing;
    uint32_t              mode_flags;
    uint32_t              tx_errors;
    char                  description[64];
};

/*
 * libusbdi callbacks carry no user pointer, so the one transport of this
 * process is reachable here. A driver process serves a single adapter.
 */
static gsusb_t *instance;

/* VID:PID pairs of adapters that speak gs_usb. */
static const struct {
    uint16_t vid, pid;
} KNOWN_ADAPTERS[] = {
    {0x1d50, 0x606f}, /* candleLight, CANable with candleLight firmware */
    {0x1209, 0x2323}, /* candleLight (pid.codes) */
    {0x1cd2, 0x606f}, /* CES CANext FD */
    {0x16d0, 0x10b8}, /* ABE CANdebugger FD */
    {0x16d0, 0x0f30}, /* Xylanta SAINT3 */
};

static int adapter_wanted(const gsusb_t *gs, uint32_t vid, uint32_t pid) {
    if (gs->cfg.usb_vid != 0) return vid == gs->cfg.usb_vid && pid == gs->cfg.usb_pid;
    for (size_t i = 0; i < sizeof(KNOWN_ADAPTERS) / sizeof(KNOWN_ADAPTERS[0]); i++) {
        if (vid == KNOWN_ADAPTERS[i].vid && pid == KNOWN_ADAPTERS[i].pid) return 1;
    }
    return 0;
}

/* Maps the status of a finished URB to an errno value. */
static int urb_result(struct usbd_urb *urb, uint32_t *len) {
    uint32_t status = 0, n = 0;

    if (usbd_urb_status(urb, &status, &n) != EOK && (status & USBD_URB_STATUS_MASK) == 0) return EIO;
    if (len != NULL) *len = n;
    switch (status & USBD_URB_STATUS_MASK) {
        case USBD_STATUS_CMP:
            return EOK;
        case USBD_STATUS_TIMEOUT:
            return ETIMEDOUT;
        case USBD_STATUS_ABORTED:
            return ECANCELED;
        default:
            return EIO;
    }
}

/*
 * One vendor request on the control endpoint, blocking until it completes.
 * For `dir_in` requests the reply is left in gs->ctrl_buf. Caller holds lock.
 */
static int ctrl_request(gsusb_t *gs, int dir_in, uint8_t request, uint16_t value, const uint8_t *out, uint32_t len) {
    uint32_t done = 0;
    int      rc;

    if (len > GSUSB_CTRL_BUF_LEN) return EINVAL;
    if (!dir_in && len > 0) memcpy(gs->ctrl_buf, out, len);

    rc = usbd_setup_vendor(gs->ctrl_urb, (dir_in ? URB_DIR_IN : URB_DIR_OUT) | URB_SHORT_XFER_OK, request,
                           USB_RECIPIENT_INTERFACE | USB_TYPE_VENDOR, value, gs->iface, gs->ctrl_buf, len);
    if (rc != EOK) return rc;
    rc = usbd_io(gs->ctrl_urb, gs->ep0, NULL, NULL, GSUSB_CTRL_TIMEOUT);
    if (rc != EOK) return rc;
    rc = urb_result(gs->ctrl_urb, &done);
    if (rc != EOK) return rc;
    if (dir_in && done < len) return EIO;
    return EOK;
}

static int set_mode(gsusb_t *gs, uint32_t mode, uint32_t flags) {
    uint8_t msg[GSUSB_MODE_LEN];

    gsusb_encode_mode(msg, mode, flags);
    return ctrl_request(gs, 0, GSUSB_REQ_MODE, (uint16_t)gs->cfg.channel, msg, sizeof(msg));
}

static int write_timing(gsusb_t *gs, const bt_t *bt) {
    uint8_t msg[GSUSB_BITTIMING_LEN];

    gsusb_encode_bittiming(msg, bt);
    return ctrl_request(gs, 0, GSUSB_REQ_BITTIMING, (uint16_t)gs->cfg.channel, msg, sizeof(msg));
}

static void rx_complete(struct usbd_urb *urb, struct usbd_pipe *pipe, void *handle);

static int rx_submit(gsusb_t *gs, gsusb_rx_t *rx) {
    int rc = usbd_setup_bulk(rx->urb, URB_DIR_IN | URB_SHORT_XFER_OK, rx->buf, GSUSB_RX_BUF_LEN);
    if (rc != EOK) return rc;
    return usbd_io(rx->urb, gs->ep_in, rx_complete, rx, USBD_TIME_INFINITY);
}

/* Bulk IN completion: either a frame from the bus or the echo of one we sent. */
static void rx_complete(struct usbd_urb *urb, struct usbd_pipe *pipe, void *handle) {
    gsusb_rx_t  *rx = handle;
    gsusb_t     *gs = rx->gs;
    gcan_frame_t frame;
    uint32_t     len = 0, echo_id = 0;
    uint8_t      channel = 0;
    int          deliver = 0, slot_freed = 0, rc;

    (void)pipe;
    rc = urb_result(urb, &len);

    pthread_mutex_lock(&gs->lock);
    if (gs->dev == NULL || !gs->up || rc == ECANCELED) {
        /* Adapter removed or being stopped: let the URB rest. */
        pthread_mutex_unlock(&gs->lock);
        return;
    }
    if (rc == EOK && gsusb_decode_host_frame(rx->buf, len, &echo_id, &channel, &frame) == 0) {
        rx->errors = 0;
        if (channel != gs->cfg.channel) {
            /* traffic of another channel on the same adapter */
        } else if (echo_id == GSUSB_ECHO_ID_RX) {
            deliver = 1;
        } else if (echo_id < GSUSB_TX_SLOTS && gs->tx[echo_id].busy) {
            gs->tx[echo_id].busy = 0;
            slot_freed = 1;
        }
    } else {
        rx->errors++;
        LOGW("gsusb: receive failed (%s, %u bytes)", strerror(rc == EOK ? EBADMSG : rc), (unsigned)len);
    }
    if (rx->errors < GSUSB_MAX_RX_ERRORS) {
        rc = rx_submit(gs, rx);
        if (rc != EOK) LOGE("gsusb: cannot resubmit receive URB: %s", strerror(rc));
    } else {
        LOGE("gsusb: receive URB retired after %u consecutive errors", GSUSB_MAX_RX_ERRORS);
    }
    pthread_mutex_unlock(&gs->lock);

    /* Call out without the lock held: the core may call send() from here on. */
    if (deliver) gs->ev.rx(gs->ctx, &frame);
    if (slot_freed) gs->ev.tx_ready(gs->ctx);
}

/* Bulk OUT completion. Success needs no action: the echo frees the slot. */
static void tx_complete(struct usbd_urb *urb, struct usbd_pipe *pipe, void *handle) {
    gsusb_tx_t *tx = handle;
    gsusb_t    *gs = tx->gs;
    int         rc = urb_result(urb, NULL);

    (void)pipe;
    if (rc == EOK) return;

    pthread_mutex_lock(&gs->lock);
    tx->busy = 0;
    gs->tx_errors++;
    pthread_mutex_unlock(&gs->lock);
    LOGW("gsusb: transmit failed: %s", strerror(rc));
    gs->ev.tx_ready(gs->ctx);
}

static void release_device(gsusb_t *gs) {
    for (unsigned i = 0; i < GSUSB_RX_URBS; i++) {
        if (gs->rx[i].urb != NULL) usbd_free_urb(gs->rx[i].urb);
        if (gs->rx[i].buf != NULL) usbd_free(gs->rx[i].buf);
        memset(&gs->rx[i], 0, sizeof(gs->rx[i]));
    }
    for (unsigned i = 0; i < GSUSB_TX_SLOTS; i++) {
        if (gs->tx[i].urb != NULL) usbd_free_urb(gs->tx[i].urb);
        if (gs->tx[i].buf != NULL) usbd_free(gs->tx[i].buf);
        memset(&gs->tx[i], 0, sizeof(gs->tx[i]));
    }
    if (gs->ctrl_urb != NULL) usbd_free_urb(gs->ctrl_urb);
    if (gs->ctrl_buf != NULL) usbd_free(gs->ctrl_buf);
    gs->ctrl_urb = NULL;
    gs->ctrl_buf = NULL;
    if (gs->ep_in != NULL) usbd_close_pipe(gs->ep_in);
    if (gs->ep_out != NULL) usbd_close_pipe(gs->ep_out);
    if (gs->ep0 != NULL) usbd_close_pipe(gs->ep0);
    gs->ep_in = gs->ep_out = gs->ep0 = NULL;
    if (gs->dev != NULL) usbd_detach(gs->dev);
    gs->dev = NULL;
    gs->up = 0;
}

static int alloc_io(gsusb_t *gs) {
    gs->ctrl_urb = usbd_alloc_urb(NULL);
    gs->ctrl_buf = usbd_alloc(GSUSB_CTRL_BUF_LEN);
    if (gs->ctrl_urb == NULL || gs->ctrl_buf == NULL) return ENOMEM;
    for (unsigned i = 0; i < GSUSB_RX_URBS; i++) {
        gs->rx[i].gs = gs;
        gs->rx[i].urb = usbd_alloc_urb(NULL);
        gs->rx[i].buf = usbd_alloc(GSUSB_RX_BUF_LEN);
        if (gs->rx[i].urb == NULL || gs->rx[i].buf == NULL) return ENOMEM;
    }
    for (unsigned i = 0; i < GSUSB_TX_SLOTS; i++) {
        gs->tx[i].gs = gs;
        gs->tx[i].urb = usbd_alloc_urb(NULL);
        gs->tx[i].buf = usbd_alloc(GSUSB_HOST_FRAME_LEN);
        if (gs->tx[i].urb == NULL || gs->tx[i].buf == NULL) return ENOMEM;
    }
    return EOK;
}

/* Finds the control pipe and the first bulk IN and bulk OUT endpoints. */
static int open_pipes(gsusb_t *gs, const usbd_device_instance_t *inst) {
    struct usbd_desc_node    *dev_node = NULL, *if_node = NULL, *ep_node = NULL;
    usbd_device_descriptor_t *ddesc;
    usbd_descriptors_t       *desc;
    int                       rc;

    ddesc = usbd_device_descriptor(gs->dev, &dev_node);
    if (ddesc == NULL) return ENODEV;
    rc = usbd_open_pipe(gs->dev, (usbd_descriptors_t *)ddesc, &gs->ep0);
    if (rc != EOK) return rc;

    if (usbd_interface_descriptor(gs->dev, (uint8_t)inst->config, (uint8_t)inst->iface, (uint8_t)inst->alternate,
                                  &if_node) == NULL) {
        return ENODEV;
    }
    for (int i = 0; (desc = usbd_parse_descriptors(gs->dev, if_node, USB_DESC_ENDPOINT, i, &ep_node)) != NULL; i++) {
        struct usbd_pipe **slot;

        if ((desc->endpoint.bmAttributes & 0x03u) != USB_ATTRIB_BULK) continue;
        slot = (desc->endpoint.bEndpointAddress & USB_ENDPOINT_IN) ? &gs->ep_in : &gs->ep_out;
        if (*slot != NULL) continue;
        rc = usbd_open_pipe(gs->dev, desc, slot);
        if (rc != EOK) return rc;
    }
    return (gs->ep_in != NULL && gs->ep_out != NULL) ? EOK : ENODEV;
}

/* Queries the adapter, programs bit timing and puts the channel on the bus. */
static int bring_up(gsusb_t *gs) {
    uint8_t  msg[GSUSB_HOST_FORMAT_LEN];
    uint32_t flags = 0;
    int      rc;

    /* Tells the adapter the host is little-endian. Current firmware ignores it. */
    gsusb_encode_host_format(msg);
    (void)ctrl_request(gs, 0, GSUSB_REQ_HOST_FORMAT, 1, msg, sizeof(msg));

    rc = ctrl_request(gs, 1, GSUSB_REQ_DEVICE_CONFIG, 1, NULL, GSUSB_DEVICE_CONFIG_LEN);
    if (rc != EOK) return rc;
    gsusb_decode_device_config(gs->ctrl_buf, GSUSB_DEVICE_CONFIG_LEN, &gs->dev_cfg);
    if (gs->cfg.channel >= gs->dev_cfg.channels) {
        LOGE("gsusb: channel %u requested but the adapter has %u", gs->cfg.channel, gs->dev_cfg.channels);
        return EINVAL;
    }

    rc = ctrl_request(gs, 1, GSUSB_REQ_BT_CONST, (uint16_t)gs->cfg.channel, NULL, GSUSB_BT_CONST_LEN);
    if (rc != EOK) return rc;
    gsusb_decode_bt_const(gs->ctrl_buf, GSUSB_BT_CONST_LEN, &gs->btc);

    /* Keep timing set through devctl across a re-plug; otherwise compute it. */
    if (!gs->have_timing || bt_validate(&gs->btc.limits, &gs->timing) != 0) {
        if (bt_calc(&gs->btc.limits, gs->cfg.bitrate, gs->cfg.sample_point, &gs->timing) != 0) {
            LOGE("gsusb: %u bit/s is not reachable with a %u Hz CAN clock", gs->cfg.bitrate, gs->btc.limits.fclk);
            return EINVAL;
        }
        gs->have_timing = 1;
    }

    rc = set_mode(gs, GSUSB_MODE_RESET, 0);
    if (rc != EOK) return rc;
    rc = write_timing(gs, &gs->timing);
    if (rc != EOK) return rc;

    if (gs->cfg.listen_only) {
        if (!(gs->btc.features & GSUSB_FEATURE_LISTEN_ONLY)) return ENOTSUP;
        flags |= GSUSB_FEATURE_LISTEN_ONLY;
    }
    if (gs->cfg.hw_loopback) {
        if (!(gs->btc.features & GSUSB_FEATURE_LOOP_BACK)) return ENOTSUP;
        flags |= GSUSB_FEATURE_LOOP_BACK;
    }
    /*
     * Hardware timestamps are left off: the core stamps frames with the
     * host clock, which is the clock CAN_DEVCTL_GET_TIMESTAMP reports.
     */
    gs->mode_flags = flags;

    rc = set_mode(gs, GSUSB_MODE_START, flags);
    if (rc != EOK) return rc;

    gs->up = 1;
    for (unsigned i = 0; i < GSUSB_RX_URBS; i++) {
        rc = rx_submit(gs, &gs->rx[i]);
        if (rc != EOK) {
            gs->up = 0;
            return rc;
        }
    }
    return EOK;
}

static void on_insertion(struct usbd_connection *conn, usbd_device_instance_t *inst) {
    gsusb_t *gs = instance;
    int      rc;

    if (gs == NULL) return;

    if (!adapter_wanted(gs, inst->ident.vendor, inst->ident.device)) return;

    pthread_mutex_lock(&gs->lock);
    if (gs->dev != NULL) {
        pthread_mutex_unlock(&gs->lock);
        LOGI("gsusb: ignoring a second adapter (%04x:%04x)", inst->ident.vendor, inst->ident.device);
        return;
    }
    rc = usbd_attach(conn, inst, 0, &gs->dev);
    if (rc != EOK) {
        gs->dev = NULL;
        pthread_mutex_unlock(&gs->lock);
        LOGE("gsusb: cannot attach to %04x:%04x: %s", inst->ident.vendor, inst->ident.device, strerror(rc));
        return;
    }
    gs->inst = *inst;
    gs->iface = (uint8_t)inst->iface;
    snprintf(gs->description, sizeof(gs->description), "gs_usb adapter %04x:%04x", inst->ident.vendor,
             inst->ident.device);

    rc = alloc_io(gs);
    if (rc == EOK) rc = open_pipes(gs, inst);
    if (rc == EOK) rc = bring_up(gs);
    if (rc != EOK) {
        LOGE("gsusb: %s did not start: %s", gs->description, strerror(rc));
        release_device(gs);
        pthread_mutex_unlock(&gs->lock);
        return;
    }
    pthread_mutex_unlock(&gs->lock);

    LOGN("gsusb: %s up, channel %u of %u, %u bit/s, sample point %u.%u%%", gs->description, gs->cfg.channel,
         gs->dev_cfg.channels, gs->timing.bitrate, gs->timing.sample_point / 10, gs->timing.sample_point % 10);
    gs->ev.link(gs->ctx, 1);
}

static void on_removal(struct usbd_connection *conn, usbd_device_instance_t *inst) {
    gsusb_t *gs = instance;
    int      ours;

    (void)conn;
    if (gs == NULL) return;

    pthread_mutex_lock(&gs->lock);
    ours = gs->dev != NULL && inst->path == gs->inst.path && inst->devno == gs->inst.devno;
    if (ours) release_device(gs);
    pthread_mutex_unlock(&gs->lock);
    if (!ours) return;

    LOGN("gsusb: %s removed", gs->description);
    gs->ev.link(gs->ctx, 0);
    /* Frames the core is holding for a full adapter can now be discarded. */
    gs->ev.tx_ready(gs->ctx);
}

static int gsusb_start(transport_t *t) {
    gsusb_t             *gs = (gsusb_t *)t;
    usbd_device_ident_t  ident;
    usbd_funcs_t         funcs;
    usbd_connect_parm_t  parm;
    int                  rc;

    ident.vendor = USBD_CONNECT_WILDCARD;
    ident.device = USBD_CONNECT_WILDCARD;
    ident.dclass = USBD_CONNECT_WILDCARD;
    ident.subclass = USBD_CONNECT_WILDCARD;
    ident.protocol = USBD_CONNECT_WILDCARD;

    memset(&funcs, 0, sizeof(funcs));
    funcs.nentries = _USBDI_NFUNCS;
    funcs.insertion = on_insertion;
    funcs.removal = on_removal;

    memset(&parm, 0, sizeof(parm));
    parm.vusb = USB_VERSION;
    parm.vusbd = USBD_VERSION;
    parm.argc = gs->cfg.usb_argc;
    parm.argv = gs->cfg.usb_argv;
    parm.ident = &ident;
    parm.funcs = &funcs;
    parm.connect_wait = USBD_CONNECT_WAIT;

    instance = gs;
    rc = usbd_connect(&parm, &gs->conn);
    if (rc != EOK) {
        instance = NULL;
        LOGE("gsusb: cannot connect to the USB stack (is io-usb-otg running?): %s", strerror(rc));
        return rc;
    }
    return EOK;
}

static int gsusb_send(transport_t *t, const gcan_frame_t *frame) {
    gsusb_t    *gs = (gsusb_t *)t;
    gsusb_tx_t *tx = NULL;
    int         rc;

    pthread_mutex_lock(&gs->lock);
    if (gs->dev == NULL || !gs->up) {
        pthread_mutex_unlock(&gs->lock);
        return ENETDOWN;
    }
    for (unsigned i = 0; i < GSUSB_TX_SLOTS; i++) {
        if (!gs->tx[i].busy) {
            tx = &gs->tx[i];
            /* The slot index doubles as the echo id. */
            rc = gsusb_encode_host_frame(tx->buf, i, (uint8_t)gs->cfg.channel, frame);
            break;
        }
    }
    if (tx == NULL) {
        pthread_mutex_unlock(&gs->lock);
        return EAGAIN;
    }
    if (rc != 0) {
        pthread_mutex_unlock(&gs->lock);
        return EINVAL;
    }
    rc = usbd_setup_bulk(tx->urb, URB_DIR_OUT, tx->buf, GSUSB_HOST_FRAME_LEN);
    if (rc == EOK) {
        tx->busy = 1;
        rc = usbd_io(tx->urb, gs->ep_out, tx_complete, tx, USBD_TIME_INFINITY);
        if (rc != EOK) tx->busy = 0;
    }
    if (rc != EOK) gs->tx_errors++;
    pthread_mutex_unlock(&gs->lock);
    return rc == EOK ? EOK : EIO;
}

static int gsusb_set_timing(transport_t *t, const bt_t *bt) {
    gsusb_t *gs = (gsusb_t *)t;
    bt_t     checked = *bt;
    int      rc;

    pthread_mutex_lock(&gs->lock);
    if (gs->dev == NULL) {
        pthread_mutex_unlock(&gs->lock);
        return ENETDOWN;
    }
    if (bt_validate(&gs->btc.limits, &checked) != 0) {
        pthread_mutex_unlock(&gs->lock);
        return EINVAL;
    }
    /* Timing can only change while the controller is stopped. */
    rc = set_mode(gs, GSUSB_MODE_RESET, 0);
    if (rc == EOK) rc = write_timing(gs, &checked);
    if (rc == EOK) {
        gs->timing = checked;
        for (unsigned i = 0; i < GSUSB_TX_SLOTS; i++) gs->tx[i].busy = 0; /* reset dropped them */
        rc = set_mode(gs, GSUSB_MODE_START, gs->mode_flags);
    }
    pthread_mutex_unlock(&gs->lock);
    if (rc == EOK) gs->ev.tx_ready(gs->ctx);
    return rc;
}

static void gsusb_get_info(transport_t *t, transport_info_t *info) {
    gsusb_t *gs = (gsusb_t *)t;

    memset(info, 0, sizeof(*info));
    pthread_mutex_lock(&gs->lock);
    if (gs->dev != NULL) {
        memcpy(info->description, gs->description, sizeof(info->description));
    } else {
        snprintf(info->description, sizeof(info->description), "gs_usb adapter (not attached)");
    }
    info->link_up = gs->up;
    info->have_timing = gs->have_timing;
    info->limits = gs->btc.limits;
    info->timing = gs->timing;
    info->tx_errors = gs->tx_errors;
    pthread_mutex_unlock(&gs->lock);
}

static void gsusb_destroy(transport_t *t) {
    gsusb_t *gs = (gsusb_t *)t;

    pthread_mutex_lock(&gs->lock);
    if (gs->dev != NULL) {
        (void)set_mode(gs, GSUSB_MODE_RESET, 0); /* take the adapter off the bus */
        gs->up = 0;
        usbd_abort_pipe(gs->ep_in);
        usbd_abort_pipe(gs->ep_out);
        release_device(gs);
    }
    pthread_mutex_unlock(&gs->lock);
    if (gs->conn != NULL) usbd_disconnect(gs->conn);
    instance = NULL;
    pthread_mutex_destroy(&gs->lock);
    free(gs);
}

transport_t *transport_gsusb_create(const transport_cfg_t *cfg, const transport_events_t *ev, void *ctx) {
    gsusb_t *gs = calloc(1, sizeof(*gs));
    int      rc;

    if (gs == NULL) {
        errno = ENOMEM;
        return NULL;
    }
    rc = pthread_mutex_init(&gs->lock, NULL);
    if (rc != 0) {
        free(gs);
        errno = rc;
        return NULL;
    }
    gs->base.name = "gsusb";
    gs->base.start = gsusb_start;
    gs->base.send = gsusb_send;
    gs->base.set_timing = gsusb_set_timing;
    gs->base.get_info = gsusb_get_info;
    gs->base.destroy = gsusb_destroy;
    gs->ev = *ev;
    gs->ctx = ctx;
    gs->cfg = *cfg;
    return &gs->base;
}
