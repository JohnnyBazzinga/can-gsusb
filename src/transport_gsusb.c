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
 *
 * Memory: every URB and transfer buffer is allocated once in start(), before
 * the driver gives up its privileges, and kept until destroy(). Plugging an
 * adapter in later therefore allocates nothing, and a completion callback
 * that arrives late always finds its URB and its slot still there.
 *
 * URB ownership: an URB handed to the USB stack belongs to the stack until
 * its completion callback runs (`inflight`), and is not touched before. This
 * matters in two places. The echo of a frame can be processed before the
 * completion of the URB that sent it, so a TX slot is free only when both
 * have happened. And after an unplug the cancelled URBs complete in their
 * own time; should the stack never return one, it is replaced when the next
 * adapter starts (see reclaim_urbs()) instead of being submitted again.
 */
#include <errno.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <unistd.h>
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
#define GSUSB_FIRST_TIMEOUT 100u  /* ms, for the first request after attaching (see query_device) */
#define GSUSB_CONFIG_TRIES  3u    /* times the first required request is sent if it is not answered */
#define GSUSB_ATTACH_TRIES  6u    /* times an attach is tried while another program holds the device, */
#define GSUSB_ATTACH_STEP_US 40000u /* this far apart */
#define GSUSB_MAX_RX_ERRORS 8u    /* consecutive failures before giving up on an URB */
#define GSUSB_STR_LEN       48u   /* USB string descriptors are cut to this */
#define GSUSB_PROBE_SEEN    16u   /* devices a probe remembers */
#define GSUSB_PROBE_WAIT_MS 1500u /* time a probe waits for the USB stack to report devices */
#define GSUSB_DRAIN_TRIES    25u   /* at stop: waits for cancelled transfers to come back, */
#define GSUSB_DRAIN_STEP_US 10000u /* this long each time */
#define GSUSB_ABANDONED_MAX 48u   /* URBs the stack never returned, kept to be freed at the end */

/* What the adapter says about itself in its USB string descriptors. */
typedef struct gsusb_identity {
    char manufacturer[GSUSB_STR_LEN];
    char product[GSUSB_STR_LEN];
    char serial[GSUSB_STR_LEN];
} gsusb_identity_t;

typedef struct gsusb_seen {
    uint8_t  path, devno;
    uint32_t vid, pid, dclass;
    int      reported; /* printed as an adapter; otherwise listed as "other" */
    int      busy;     /* could not be looked at: another program is using it */
} gsusb_seen_t;

typedef struct gsusb gsusb_t;

typedef struct gsusb_rx {
    gsusb_t         *gs;
    struct usbd_urb *urb;
    uint8_t         *buf;
    unsigned         errors;
    int              inflight; /* with the USB stack; its completion has not run yet */
} gsusb_rx_t;

typedef struct gsusb_tx {
    gsusb_t         *gs;
    struct usbd_urb *urb;
    uint8_t         *buf;
    int              busy;     /* the frame is in the adapter; its echo has not arrived */
    int              inflight; /* with the USB stack; its completion has not run yet */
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
    int                     closing; /* destroy() has begun: attach nothing new */
    gsusb_rx_t              rx[GSUSB_RX_URBS];
    gsusb_tx_t              tx[GSUSB_TX_SLOTS];
    struct usbd_urb        *abandoned[GSUSB_ABANDONED_MAX];
    unsigned                nabandoned;

    gsusb_device_config_t dev_cfg;
    gsusb_bt_const_t      btc;
    bt_t                  timing;
    int                   have_timing;
    uint32_t              mode_flags;
    uint32_t              tx_errors;
    char                  description[64];

    /* Probe mode (transport_gsusb_probe): report adapters, start nothing. */
    int          probe;
    unsigned     probe_found;
    gsusb_seen_t seen[GSUSB_PROBE_SEEN];
    unsigned     nseen;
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

/*
 * Maps the status of a finished URB to an errno value. `raw`, if not NULL,
 * receives the status word of the USB stack for log messages.
 */
static int urb_result(struct usbd_urb *urb, uint32_t *len, uint32_t *raw) {
    uint32_t status = 0, n = 0;
    int      rc = usbd_urb_status(urb, &status, &n);

    if (raw != NULL) *raw = status;
    if (rc != EOK && (status & USBD_URB_STATUS_MASK) == 0) return EIO;
    if (len != NULL) *len = n;
    switch (status & USBD_URB_STATUS_MASK) {
        case USBD_STATUS_CMP:
            return EOK;
        default:
            break;
    }
    /* The stack reports a timeout together with "completed with error". */
    if (status & USBD_STATUS_TIMEOUT) return ETIMEDOUT;
    if (status & USBD_STATUS_ABORTED) return ECANCELED;
    return EIO;
}

/*
 * One vendor request on the control endpoint, blocking until it completes.
 * For `dir_in` requests the reply is left in gs->ctrl_buf. Caller holds lock.
 */
static int ctrl_request_within(gsusb_t *gs, int dir_in, uint8_t request, uint16_t value, const uint8_t *out,
                               uint32_t len, uint32_t timeout_ms) {
    uint32_t done = 0, raw = 0;
    int      rc;

    if (len > GSUSB_CTRL_BUF_LEN) return EINVAL;
    if (!dir_in && len > 0) memcpy(gs->ctrl_buf, out, len);

    rc = usbd_setup_vendor(gs->ctrl_urb, (dir_in ? URB_DIR_IN : URB_DIR_OUT) | URB_SHORT_XFER_OK, request,
                           USB_RECIPIENT_INTERFACE | USB_TYPE_VENDOR, value, gs->iface, gs->ctrl_buf, len);
    if (rc == EOK) rc = usbd_io(gs->ctrl_urb, gs->ep0, NULL, NULL, timeout_ms);
    if (rc == EOK) rc = urb_result(gs->ctrl_urb, &done, &raw);
    if (rc == EOK && dir_in && done < len) rc = EIO;
    LOGD("gsusb: control request %u %s, value %u, %u byte(s): %s (%u transferred, URB status 0x%08x)", request,
         dir_in ? "in" : "out", value, (unsigned)len, rc == EOK ? "ok" : strerror(rc), (unsigned)done, (unsigned)raw);
    return rc;
}

static int ctrl_request(gsusb_t *gs, int dir_in, uint8_t request, uint16_t value, const uint8_t *out, uint32_t len) {
    return ctrl_request_within(gs, dir_in, request, value, out, len, GSUSB_CTRL_TIMEOUT);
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
    rx->inflight = 1; /* before the call: the completion may run inside it */
    rc = usbd_io(rx->urb, gs->ep_in, rx_complete, rx, USBD_TIME_INFINITY);
    if (rc != EOK) rx->inflight = 0;
    return rc;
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
    rc = urb_result(urb, &len, NULL);

    pthread_mutex_lock(&gs->lock);
    if (urb != rx->urb) {
        /* An URB that was given up on and replaced: nothing here is its business. */
        pthread_mutex_unlock(&gs->lock);
        return;
    }
    rx->inflight = 0;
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
            /* If the URB is still out, its completion reports the slot free. */
            slot_freed = !gs->tx[echo_id].inflight;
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

/*
 * Bulk OUT completion: the URB is ours again. On success the frame is in
 * the adapter and its echo frees the slot (it may already have); on failure
 * no echo will come.
 */
static void tx_complete(struct usbd_urb *urb, struct usbd_pipe *pipe, void *handle) {
    gsusb_tx_t *tx = handle;
    gsusb_t    *gs = tx->gs;
    int         rc = urb_result(urb, NULL, NULL);
    int         live, slot_freed;

    (void)pipe;
    pthread_mutex_lock(&gs->lock);
    if (urb != tx->urb) {
        pthread_mutex_unlock(&gs->lock);
        return;
    }
    tx->inflight = 0;
    /* An URB cancelled because the adapter went away is not a lost frame. */
    live = gs->dev != NULL && gs->up;
    if (rc != EOK) {
        tx->busy = 0;
        if (live) gs->tx_errors++;
    }
    slot_freed = live && !tx->busy;
    pthread_mutex_unlock(&gs->lock);

    if (rc != EOK && live) LOGW("gsusb: transmit failed: %s", strerror(rc));
    if (slot_freed) gs->ev.tx_ready(gs->ctx);
}

/*
 * Lets go of the adapter; the URBs and buffers stay for the next one. `gone`
 * says the adapter was unplugged, in which case the USB stack has already
 * cancelled what was in flight. Caller holds lock.
 */
static void release_device(gsusb_t *gs, int gone) {
    gs->up = 0;
    if (!gone) {
        if (gs->ep_in != NULL) usbd_abort_pipe(gs->ep_in);
        if (gs->ep_out != NULL) usbd_abort_pipe(gs->ep_out);
    }
    if (gs->ep_in != NULL) usbd_close_pipe(gs->ep_in);
    if (gs->ep_out != NULL) usbd_close_pipe(gs->ep_out);
    if (gs->ep0 != NULL) usbd_close_pipe(gs->ep0);
    gs->ep_in = gs->ep_out = gs->ep0 = NULL;
    if (gs->dev != NULL) usbd_detach(gs->dev);
    gs->dev = NULL;
    for (unsigned i = 0; i < GSUSB_TX_SLOTS; i++) gs->tx[i].busy = 0;
    for (unsigned i = 0; i < GSUSB_RX_URBS; i++) gs->rx[i].errors = 0;
}

/*
 * Replaces an URB the USB stack still holds. The old one is kept aside and
 * freed in destroy(), when the stack's threads no longer run.
 */
static int renew_urb(gsusb_t *gs, struct usbd_urb **urb) {
    struct usbd_urb *fresh = usbd_alloc_urb(NULL);

    if (fresh == NULL) return ENOMEM;
    if (gs->nabandoned < GSUSB_ABANDONED_MAX) gs->abandoned[gs->nabandoned++] = *urb;
    *urb = fresh;
    return EOK;
}

/*
 * Called when an adapter starts. Every URB should be back by now: those of
 * a previous adapter were cancelled when it was unplugged. One that is not
 * must not be submitted again, so it is replaced; if that fails its slot
 * stays out of use.
 */
static void reclaim_urbs(gsusb_t *gs) {
    unsigned stale = 0;

    for (unsigned i = 0; i < GSUSB_RX_URBS; i++) {
        if (!gs->rx[i].inflight) continue;
        stale++;
        if (renew_urb(gs, &gs->rx[i].urb) == EOK) gs->rx[i].inflight = 0;
    }
    for (unsigned i = 0; i < GSUSB_TX_SLOTS; i++) {
        if (!gs->tx[i].inflight) continue;
        stale++;
        if (renew_urb(gs, &gs->tx[i].urb) == EOK) gs->tx[i].inflight = 0;
    }
    if (stale > 0) LOGW("gsusb: the USB stack did not return %u transfer(s) of the previous adapter; replaced", stale);
}

static void free_io(gsusb_t *gs) {
    for (unsigned i = 0; i < gs->nabandoned; i++) usbd_free_urb(gs->abandoned[i]);
    gs->nabandoned = 0;
    for (unsigned i = 0; i < GSUSB_RX_URBS; i++) {
        if (gs->rx[i].urb != NULL) usbd_free_urb(gs->rx[i].urb);
        if (gs->rx[i].buf != NULL) usbd_free(gs->rx[i].buf);
        gs->rx[i].urb = NULL;
        gs->rx[i].buf = NULL;
        gs->rx[i].inflight = 0;
    }
    for (unsigned i = 0; i < GSUSB_TX_SLOTS; i++) {
        if (gs->tx[i].urb != NULL) usbd_free_urb(gs->tx[i].urb);
        if (gs->tx[i].buf != NULL) usbd_free(gs->tx[i].buf);
        gs->tx[i].urb = NULL;
        gs->tx[i].buf = NULL;
        gs->tx[i].inflight = 0;
    }
    if (gs->ctrl_urb != NULL) usbd_free_urb(gs->ctrl_urb);
    if (gs->ctrl_buf != NULL) usbd_free(gs->ctrl_buf);
    gs->ctrl_urb = NULL;
    gs->ctrl_buf = NULL;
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

/* Copies one USB string descriptor as printable ASCII; empty if there is none. */
static void copy_string(struct usbd_device *dev, uint8_t index, int langid, char *out, size_t size) {
    const char *text;
    size_t      n = 0;

    out[0] = '\0';
    if (index == 0) return;
    text = usbd_string(dev, index, langid);
    if (text == NULL) return;
    for (; *text != '\0' && n + 1 < size; text++) {
        unsigned char c = (unsigned char)*text;
        out[n++] = (c >= 0x20 && c < 0x7f) ? (char)c : '?';
    }
    while (n > 0 && out[n - 1] == ' ') n--;
    out[n] = '\0';
}

static void read_identity(struct usbd_device *dev, gsusb_identity_t *id) {
    struct usbd_desc_node    *node = NULL;
    usbd_device_descriptor_t *ddesc = usbd_device_descriptor(dev, &node);
    usbd_string_descriptor_t *langs;
    int                       langid = 0x0409; /* US English, unless the device lists another */

    memset(id, 0, sizeof(*id));
    if (ddesc == NULL) return;
    node = NULL;
    langs = usbd_languages_descriptor(dev, &node);
    if (langs != NULL && langs->bLength >= 4) langid = langs->bString[0];
    copy_string(dev, ddesc->iManufacturer, langid, id->manufacturer, sizeof(id->manufacturer));
    copy_string(dev, ddesc->iProduct, langid, id->product, sizeof(id->product));
    copy_string(dev, ddesc->iSerialNumber, langid, id->serial, sizeof(id->serial));
}

/*
 * Opens the control pipe and the first bulk IN and bulk OUT endpoints of the
 * interface. Returns ENXIO if the interface has no such pair.
 */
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

        LOGD("gsusb: endpoint 0x%02x, attributes 0x%02x, max packet %u", desc->endpoint.bEndpointAddress,
             desc->endpoint.bmAttributes, (unsigned)desc->endpoint.wMaxPacketSize);
        if ((desc->endpoint.bmAttributes & 0x03u) != USB_ATTRIB_BULK) continue;
        slot = (desc->endpoint.bEndpointAddress & USB_ENDPOINT_IN) ? &gs->ep_in : &gs->ep_out;
        if (*slot != NULL) continue;
        rc = usbd_open_pipe(gs->dev, desc, slot);
        if (rc != EOK) return rc;
    }
    /* ENXIO: an interface without a bulk pair, e.g. the adapter's DFU interface. */
    return (gs->ep_in != NULL && gs->ep_out != NULL) ? EOK : ENXIO;
}

/* Asks the adapter how many channels it has and which firmware it runs. */
static int query_device(gsusb_t *gs) {
    uint8_t msg[GSUSB_HOST_FORMAT_LEN];
    int     rc;

    /*
     * The first control request after attaching can go unanswered. Seen with
     * candleLight firmware on a Raspberry Pi 5 whenever an earlier driver
     * instance had started the adapter and stopped in the regular way (not
     * when it was killed): the first request, whichever it is and however
     * long after, times out, and the next ones are answered.
     *
     * So the first request is the one that may be lost: it tells the adapter
     * the host is little-endian, which current firmware ignores. It gets a
     * short timeout. The first request that matters is sent again if it
     * times out.
     */
    gsusb_encode_host_format(msg);
    (void)ctrl_request_within(gs, 0, GSUSB_REQ_HOST_FORMAT, 1, msg, sizeof(msg), GSUSB_FIRST_TIMEOUT);

    for (unsigned attempt = 1;; attempt++) {
        rc = ctrl_request(gs, 1, GSUSB_REQ_DEVICE_CONFIG, 1, NULL, GSUSB_DEVICE_CONFIG_LEN);
        if (rc != ETIMEDOUT || attempt == GSUSB_CONFIG_TRIES) break;
    }
    if (rc != EOK) return rc;
    gsusb_decode_device_config(gs->ctrl_buf, GSUSB_DEVICE_CONFIG_LEN, &gs->dev_cfg);
    return EOK;
}

/* Asks for the CAN clock, bit-timing limits and features of one channel. */
static int query_channel(gsusb_t *gs, unsigned channel, gsusb_bt_const_t *btc) {
    int rc = ctrl_request(gs, 1, GSUSB_REQ_BT_CONST, (uint16_t)channel, NULL, GSUSB_BT_CONST_LEN);

    if (rc != EOK) return rc;
    gsusb_decode_bt_const(gs->ctrl_buf, GSUSB_BT_CONST_LEN, btc);
    return EOK;
}

/* Queries the adapter, programs bit timing and puts the channel on the bus. */
static int bring_up(gsusb_t *gs) {
    uint32_t flags = 0;
    unsigned listening = 0;
    int      rc;

    rc = query_device(gs);
    if (rc != EOK) return rc;
    if (gs->cfg.channel >= gs->dev_cfg.channels) {
        LOGE("gsusb: channel %u requested but the adapter has %u", gs->cfg.channel, gs->dev_cfg.channels);
        return EINVAL;
    }
    rc = query_channel(gs, gs->cfg.channel, &gs->btc);
    if (rc != EOK) return rc;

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

    reclaim_urbs(gs);
    rc = set_mode(gs, GSUSB_MODE_START, flags);
    if (rc != EOK) return rc;

    gs->up = 1;
    for (unsigned i = 0; i < GSUSB_RX_URBS; i++) {
        if (gs->rx[i].inflight) continue; /* could not be replaced */
        rc = rx_submit(gs, &gs->rx[i]);
        if (rc != EOK) {
            gs->up = 0;
            return rc;
        }
        listening++;
    }
    if (listening == 0) {
        gs->up = 0;
        return ENOMEM;
    }
    return EOK;
}

/* Probe mode: remembers a device so that it is printed once. Caller holds lock. */
static gsusb_seen_t *probe_remember(gsusb_t *gs, const usbd_device_instance_t *inst) {
    for (unsigned i = 0; i < gs->nseen; i++) {
        if (gs->seen[i].path == inst->path && gs->seen[i].devno == inst->devno) return &gs->seen[i];
    }
    if (gs->nseen == GSUSB_PROBE_SEEN) return NULL;
    gs->seen[gs->nseen] = (gsusb_seen_t){.path = inst->path,
                                         .devno = inst->devno,
                                         .vid = inst->ident.vendor,
                                         .pid = inst->ident.device,
                                         .dclass = inst->ident.dclass};
    return &gs->seen[gs->nseen++];
}

static void print_features(uint32_t features) {
    static const struct {
        uint32_t    bit;
        const char *name;
    } NAMES[] = {
        {GSUSB_FEATURE_LISTEN_ONLY, "listen-only"},   {GSUSB_FEATURE_LOOP_BACK, "loopback"},
        {GSUSB_FEATURE_TRIPLE_SAMPLE, "triple sampling"}, {GSUSB_FEATURE_ONE_SHOT, "one-shot"},
        {GSUSB_FEATURE_HW_TIMESTAMP, "hardware timestamps"}, {GSUSB_FEATURE_IDENTIFY, "identify"},
        {GSUSB_FEATURE_FD, "CAN FD"},                 {GSUSB_FEATURE_BERR_REPORTING, "bus error reporting"},
    };
    int any = 0;

    for (size_t i = 0; i < sizeof(NAMES) / sizeof(NAMES[0]); i++) {
        if (features & NAMES[i].bit) {
            printf("%s%s", any ? ", " : "", NAMES[i].name);
            any = 1;
        }
    }
    printf("%s (0x%x)\n", any ? "" : "none", (unsigned)features);
}

/*
 * Probe mode: prints what an adapter answered. `rc` is the result of opening
 * its pipes and of query_device(). A device that is not printed here ends up
 * in the list of other devices. Caller holds lock.
 */
static void probe_report(gsusb_t *gs, const usbd_device_instance_t *inst, const gsusb_identity_t *id, int rc) {
    gsusb_seen_t *seen = probe_remember(gs, inst);

    if (rc == ENXIO) {
        /* E.g. the firmware-update interface of the adapter: not worth a line. */
        LOGD("gsusb: interface %u of %04x:%04x has no bulk endpoint pair", (unsigned)inst->iface,
             (unsigned)inst->ident.vendor, (unsigned)inst->ident.device);
        return;
    }
    if (seen != NULL) seen->reported = 1;
    printf("%04x:%04x  serial %s  (bus %u, device %u, interface %u)\n", (unsigned)inst->ident.vendor,
           (unsigned)inst->ident.device, id->serial[0] != '\0' ? id->serial : "(none)", inst->path, inst->devno,
           (unsigned)inst->iface);
    if (id->manufacturer[0] != '\0' || id->product[0] != '\0') {
        printf("    %s%s%s\n", id->manufacturer, id->manufacturer[0] != '\0' && id->product[0] != '\0' ? ", " : "",
               id->product);
    }
    if (rc != EOK) {
        printf("    does not answer gs_usb requests: %s\n", strerror(rc));
        return;
    }
    gs->probe_found++;
    printf("    %u channel%s, firmware version %u, hardware version %u\n", gs->dev_cfg.channels,
           gs->dev_cfg.channels == 1 ? "" : "s", (unsigned)gs->dev_cfg.sw_version, (unsigned)gs->dev_cfg.hw_version);
    for (unsigned ch = 0; ch < gs->dev_cfg.channels; ch++) {
        gsusb_bt_const_t btc;

        rc = query_channel(gs, ch, &btc);
        if (rc != EOK) {
            printf("    channel %u: no answer to the bit-timing query: %s\n", ch, strerror(rc));
            continue;
        }
        printf("    channel %u: CAN clock %u Hz; tseg1 %u-%u, tseg2 %u-%u, sjw 1-%u, brp %u-%u step %u\n", ch,
               (unsigned)btc.limits.fclk, (unsigned)btc.limits.tseg1_min, (unsigned)btc.limits.tseg1_max,
               (unsigned)btc.limits.tseg2_min, (unsigned)btc.limits.tseg2_max, (unsigned)btc.limits.sjw_max,
               (unsigned)btc.limits.brp_min, (unsigned)btc.limits.brp_max, (unsigned)btc.limits.brp_inc);
        printf("               features: ");
        print_features(btc.features);
    }
}

static void on_insertion(struct usbd_connection *conn, usbd_device_instance_t *inst) {
    gsusb_t         *gs = instance;
    gsusb_identity_t id;
    int              rc;

    if (gs == NULL) return;

    LOGD("gsusb: USB device %04x:%04x, class 0x%02x, bus %u device %u, interface %u", (unsigned)inst->ident.vendor,
         (unsigned)inst->ident.device, (unsigned)inst->ident.dclass, inst->path, inst->devno, (unsigned)inst->iface);

    pthread_mutex_lock(&gs->lock);
    if (gs->closing || gs->ctrl_urb == NULL) {
        pthread_mutex_unlock(&gs->lock);
        return;
    }
    if (!adapter_wanted(gs, inst->ident.vendor, inst->ident.device)) {
        if (gs->probe) (void)probe_remember(gs, inst);
        pthread_mutex_unlock(&gs->lock);
        return;
    }
    if (gs->dev != NULL) {
        /* Another interface of the adapter in use is reported like a device. */
        int same = inst->path == gs->inst.path && inst->devno == gs->inst.devno;

        pthread_mutex_unlock(&gs->lock);
        if (!same) {
            LOGI("gsusb: leaving another adapter alone (%04x:%04x, bus %u device %u)", (unsigned)inst->ident.vendor,
                 (unsigned)inst->ident.device, inst->path, inst->devno);
        }
        return;
    }
    /*
     * Another driver instance that is looking for its own adapter holds this
     * one for a moment while it reads the serial number, so "busy" is tried
     * again a few times. An adapter that stays busy belongs to someone else.
     */
    for (unsigned attempt = 1;; attempt++) {
        rc = usbd_attach(conn, inst, 0, &gs->dev);
        if (rc != EBUSY || attempt == GSUSB_ATTACH_TRIES) break;
        usleep(GSUSB_ATTACH_STEP_US);
    }
    if (rc != EOK) {
        gs->dev = NULL;
        if (rc == EBUSY && gs->probe) {
            gsusb_seen_t *seen = probe_remember(gs, inst);

            if (seen != NULL) seen->busy = 1;
        }
        pthread_mutex_unlock(&gs->lock);
        if (rc == EBUSY) {
            LOGI("gsusb: leaving %04x:%04x (bus %u device %u) alone: another program is using it",
                 (unsigned)inst->ident.vendor, (unsigned)inst->ident.device, inst->path, inst->devno);
        } else {
            LOGE("gsusb: cannot attach to %04x:%04x: %s", (unsigned)inst->ident.vendor,
                 (unsigned)inst->ident.device, strerror(rc));
        }
        return;
    }
    read_identity(gs->dev, &id);
    if (gs->cfg.usb_serial != NULL && strcasecmp(gs->cfg.usb_serial, id.serial) != 0) {
        release_device(gs, 0);
        pthread_mutex_unlock(&gs->lock);
        LOGI("gsusb: leaving the adapter with serial number '%s' alone (-S asks for '%s')", id.serial,
             gs->cfg.usb_serial);
        return;
    }
    gs->inst = *inst;
    gs->iface = (uint8_t)inst->iface;
    snprintf(gs->description, sizeof(gs->description), "gs_usb adapter %04x:%04x%s%.30s",
             (unsigned)(inst->ident.vendor & 0xffffu), (unsigned)(inst->ident.device & 0xffffu),
             id.serial[0] != '\0' ? " serial " : "", id.serial);

    rc = open_pipes(gs, inst);
    if (gs->probe) {
        if (rc == EOK) rc = query_device(gs);
        probe_report(gs, inst, &id, rc);
        release_device(gs, 0);
        pthread_mutex_unlock(&gs->lock);
        return;
    }
    if (rc == ENXIO) {
        release_device(gs, 0);
        pthread_mutex_unlock(&gs->lock);
        LOGD("gsusb: interface %u of %s has no bulk endpoint pair", (unsigned)inst->iface, gs->description);
        return;
    }
    if (rc == EOK) rc = bring_up(gs);
    if (rc != EOK) {
        release_device(gs, 0);
        pthread_mutex_unlock(&gs->lock);
        LOGE("gsusb: %s did not start: %s", gs->description, strerror(rc));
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
    if (ours) release_device(gs, 1);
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

    /*
     * The USB stack may report an adapter that is already plugged in before
     * usbd_connect() returns. The insertion callback waits on this lock
     * until the URBs exist.
     */
    pthread_mutex_lock(&gs->lock);
    instance = gs;
    rc = usbd_connect(&parm, &gs->conn);
    if (rc != EOK) {
        instance = NULL;
        gs->conn = NULL;
        pthread_mutex_unlock(&gs->lock);
        LOGE("gsusb: cannot connect to the USB stack (is io-usb-otg running?): %s", strerror(rc));
        return rc;
    }
    rc = alloc_io(gs);
    if (rc != EOK) {
        free_io(gs); /* the insertion callback now finds no URBs and does nothing */
        pthread_mutex_unlock(&gs->lock);
        LOGE("gsusb: cannot allocate USB transfer buffers: %s", strerror(rc));
        return rc;
    }
    pthread_mutex_unlock(&gs->lock);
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
        if (!gs->tx[i].busy && !gs->tx[i].inflight) {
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
        tx->inflight = 1; /* before the call: the completion may run inside it */
        rc = usbd_io(tx->urb, gs->ep_out, tx_complete, tx, USBD_TIME_INFINITY);
        if (rc != EOK) tx->busy = tx->inflight = 0;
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

/* URBs the USB stack has not returned yet. */
static unsigned urbs_out(gsusb_t *gs) {
    unsigned n = 0;

    pthread_mutex_lock(&gs->lock);
    for (unsigned i = 0; i < GSUSB_RX_URBS; i++) n += gs->rx[i].inflight != 0;
    for (unsigned i = 0; i < GSUSB_TX_SLOTS; i++) n += gs->tx[i].inflight != 0;
    pthread_mutex_unlock(&gs->lock);
    return n;
}

static void gsusb_destroy(transport_t *t) {
    gsusb_t *gs = (gsusb_t *)t;

    pthread_mutex_lock(&gs->lock);
    gs->closing = 1;
    if (gs->dev != NULL) {
        if (gs->up) (void)set_mode(gs, GSUSB_MODE_RESET, 0); /* take the adapter off the bus */
        release_device(gs, 0);
    }
    pthread_mutex_unlock(&gs->lock);

    /* Give the completions of the cancelled transfers time to arrive. */
    for (unsigned i = 0; i < GSUSB_DRAIN_TRIES && urbs_out(gs) > 0; i++) usleep(GSUSB_DRAIN_STEP_US);

    /*
     * URBs and buffers are freed while the connection exists: their memory
     * belongs to it, and freeing them after usbd_disconnect() crashes. A
     * completion that still arrives finds its slot empty and does nothing.
     */
    pthread_mutex_lock(&gs->lock);
    free_io(gs);
    pthread_mutex_unlock(&gs->lock);
    /* Stops the callback threads. */
    if (gs->conn != NULL) usbd_disconnect(gs->conn);
    instance = NULL;
    pthread_mutex_destroy(&gs->lock);
    free(gs);
}

transport_t *transport_gsusb_create(const transport_cfg_t *cfg, const transport_events_t *ev, void *ctx) {
    gsusb_t            *gs = calloc(1, sizeof(*gs));
    pthread_mutexattr_t attr;
    int                 rc;

    if (gs == NULL) {
        errno = ENOMEM;
        return NULL;
    }
    /*
     * Recursive: aborting a pipe while holding the lock may run the
     * completion callbacks, which take it too, on the same thread.
     */
    rc = pthread_mutexattr_init(&attr);
    if (rc == 0) {
        rc = pthread_mutexattr_settype(&attr, PTHREAD_MUTEX_RECURSIVE);
        if (rc == 0) rc = pthread_mutex_init(&gs->lock, &attr);
        pthread_mutexattr_destroy(&attr);
    }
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

int transport_gsusb_probe(const transport_cfg_t *cfg) {
    static const transport_events_t no_events; /* a probe starts no traffic */
    gsusb_t *gs = (gsusb_t *)transport_gsusb_create(cfg, &no_events, NULL);
    unsigned found, others = 0;
    int      rc;

    if (gs == NULL) return errno;
    gs->probe = 1;
    rc = gsusb_start(&gs->base);
    if (rc != EOK) {
        gsusb_destroy(&gs->base);
        return rc;
    }
    /* Devices already plugged in are reported through the insertion callback. */
    usleep(GSUSB_PROBE_WAIT_MS * 1000u);

    pthread_mutex_lock(&gs->lock);
    gs->closing = 1; /* the report is complete; ignore what is plugged in from now on */
    found = gs->probe_found;
    for (unsigned i = 0; i < gs->nseen; i++) {
        const gsusb_seen_t *seen = &gs->seen[i];

        if (seen->reported) continue;
        if (others++ == 0) printf("Other USB devices:\n");
        printf("    %04x:%04x  class 0x%02x  (bus %u, device %u)%s\n", (unsigned)seen->vid, (unsigned)seen->pid,
               (unsigned)seen->dclass, seen->path, seen->devno,
               seen->busy ? "  in use by another program, such as a running can-gsusb" : "");
    }
    pthread_mutex_unlock(&gs->lock);
    if (found == 0) {
        printf("No gs_usb adapter found%s.\n",
               cfg->usb_serial != NULL ? " with that serial number" : cfg->usb_vid != 0 ? " with that id" : "");
    }
    fflush(stdout);
    gsusb_destroy(&gs->base);
    return found > 0 ? EOK : ENODEV;
}
