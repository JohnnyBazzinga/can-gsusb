/*
 * Copyright 2026 can-gsusb contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * A simulated USB stack with simulated gs_usb adapters, for testing
 * src/transport_gsusb.c on the build host. It implements the functions of
 * the USB client library the driver calls (tests/fake_usb/sys/usbdi.h) and
 * the controls in fake_usb.h.
 *
 * The adapter model is written from the gs_usb protocol definition,
 * separately from src/gsusb_proto.c, so that the two check each other. It
 * says nothing about how a real adapter or the real USB stack behaves
 * beyond that. Where the real behaviour is not known to us, the model
 * takes the case that is harder for the driver:
 *
 *   - callbacks come from one stack thread, never from the caller's thread,
 *     except that aborting a pipe completes its URBs inside the call;
 *   - when an adapter is unplugged, the removal callback comes first and
 *     the cancelled URBs complete after it;
 *   - an adapter can be attached by one client at a time.
 *
 * Two things are modelled after what the real stack was seen to do on QNX
 * 8.0: a refused control request completes with "stall" and the call itself
 * succeeds; and URBs and buffers belong to the connection, so freeing them
 * after usbd_disconnect() is a mistake (there it crashes).
 */
#include <errno.h>
#include <pthread.h>
#include <stdlib.h>
#include <string.h>

#include <sys/usb100.h>
#include <sys/usbdi.h>

#include "fake_usb.h"

#define MAX_ADAPTERS 16u
#define MAX_PACKETS  64u
#define MAX_WAITING  16u
#define MAX_JOBS     512u
#define FRAME_LEN    20u

struct usbd_connection {
    int unused;
};

typedef struct adapter adapter_t;

struct usbd_device {
    adapter_t *ad;
};

struct usbd_pipe {
    adapter_t *ad;
    uint8_t    ep;
    int        open;
};

struct usbd_urb {
    uint32_t          flags;
    void             *addr;
    uint32_t          len;
    uint16_t          request, rtype, value, index;
    uint32_t          status, done;
    usbd_done_t       func;
    void             *handle;
    struct usbd_pipe *pipe;
    int               pending; /* submitted; its completion has not been delivered */
};

typedef struct packet {
    uint8_t  bytes[32];
    unsigned len;
} packet_t;

struct adapter {
    fake_adapter_desc_t         desc;
    fake_adapter_state_t        st;
    uint8_t                     devno;
    struct usbd_device          dev;
    struct usbd_pipe            pipes[3]; /* control, bulk IN, bulk OUT */
    usbd_device_descriptor_t    ddesc;
    usbd_interface_descriptor_t ifdesc[2];
    usbd_descriptors_t          epdesc[2];
    unsigned                    nifaces;
    packet_t                    inq[MAX_PACKETS]; /* waiting to be read by the host */
    unsigned                    inq_n;
    packet_t                    held[MAX_PACKETS]; /* echoes not released yet */
    int                         hold;              /* keep echoes back: a busy bus */
    int                         hold_out;          /* take no frames from the host */
    int                         delay_out;         /* keep back the completions of OUT URBs */
    struct usbd_urb            *delayed[MAX_WAITING];
    unsigned                    ndelayed;
    unsigned                    fail_out;          /* frames from the host still to fail */
    unsigned                    lose_ctrl;         /* control requests still to go unanswered */
    unsigned                    busy_attach;       /* attach attempts still to be refused as busy */
    struct usbd_urb            *waiting[MAX_WAITING];
    unsigned                    nwaiting;
    uint8_t                     sent[MAX_PACKETS][FRAME_LEN];
};

enum { JOB_INSERT, JOB_REMOVE, JOB_COMPLETE };

typedef struct job {
    int              kind;
    adapter_t       *ad;
    unsigned         iface;
    struct usbd_urb *urb;
} job_t;

static struct {
    pthread_mutex_t lock;
    pthread_cond_t  wake, idle;
    adapter_t       ad[MAX_ADAPTERS];
    unsigned        nad;
    job_t           jobs[MAX_JOBS];
    unsigned        jhead, jcount;
    int             connected, stop, busy;
    usbd_funcs_t    funcs;
    pthread_t       thread;
    unsigned        misuse, live;
    int             lose_cancelled;
    struct usbd_urb *lost[64];
    unsigned        nlost;
} fk = {.lock = PTHREAD_MUTEX_INITIALIZER, .wake = PTHREAD_COND_INITIALIZER, .idle = PTHREAD_COND_INITIALIZER};

static struct usbd_connection the_connection;

/* Notes a mistake; the first one is kept for the test report. */
static unsigned first_misuse_line;
static void misuse(unsigned line) {
    if (fk.misuse++ == 0) first_misuse_line = line;
}

static uint32_t get32(const uint8_t *p) {
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static void put32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

/* All static functions below are called with fk.lock held. */

static void push_job(int kind, adapter_t *ad, unsigned iface, struct usbd_urb *urb) {
    if (fk.jcount == MAX_JOBS) {
        misuse(__LINE__);
        return;
    }
    fk.jobs[(fk.jhead + fk.jcount++) % MAX_JOBS] = (job_t){.kind = kind, .ad = ad, .iface = iface, .urb = urb};
    pthread_cond_signal(&fk.wake);
}

static void announce(adapter_t *ad) {
    if (ad->nifaces == 2 && ad->desc.dfu_first) {
        push_job(JOB_INSERT, ad, 1, NULL);
        push_job(JOB_INSERT, ad, 0, NULL);
    } else {
        for (unsigned i = 0; i < ad->nifaces; i++) push_job(JOB_INSERT, ad, i, NULL);
    }
}

/* Removes and returns the oldest URB waiting on `pipe`, or NULL. */
static struct usbd_urb *take_waiting(adapter_t *ad, const struct usbd_pipe *pipe) {
    for (unsigned i = 0; i < ad->nwaiting; i++) {
        struct usbd_urb *urb = ad->waiting[i];

        if (urb->pipe != pipe) continue;
        memmove(&ad->waiting[i], &ad->waiting[i + 1], (--ad->nwaiting - i) * sizeof(ad->waiting[0]));
        return urb;
    }
    return NULL;
}

static void count_in_pending(adapter_t *ad) {
    unsigned n = 0;

    for (unsigned i = 0; i < ad->nwaiting; i++) n += ad->waiting[i]->pipe == &ad->pipes[1];
    ad->st.in_pending = n;
}

/* Reports the completions that were kept back. */
static void flush_delayed(adapter_t *ad) {
    for (unsigned i = 0; i < ad->ndelayed; i++) push_job(JOB_COMPLETE, ad, 0, ad->delayed[i]);
    ad->ndelayed = 0;
}

/* Hands waiting packets to waiting receive URBs. */
static void deliver(adapter_t *ad) {
    while (ad->inq_n > 0) {
        struct usbd_urb *urb = take_waiting(ad, &ad->pipes[1]);
        packet_t        *pkt = &ad->inq[0];
        uint32_t         n;

        if (urb == NULL) break;
        n = pkt->len < urb->len ? pkt->len : urb->len;
        memcpy(urb->addr, pkt->bytes, n);
        urb->done = n;
        urb->status = USBD_STATUS_CMP;
        memmove(&ad->inq[0], &ad->inq[1], --ad->inq_n * sizeof(ad->inq[0]));
        push_job(JOB_COMPLETE, ad, 0, urb);
    }
    count_in_pending(ad);
}

static void queue_in(adapter_t *ad, const uint8_t *bytes, unsigned len) {
    if (ad->inq_n == MAX_PACKETS || len > sizeof(ad->inq[0].bytes)) {
        misuse(__LINE__);
        return;
    }
    memcpy(ad->inq[ad->inq_n].bytes, bytes, len);
    ad->inq[ad->inq_n++].len = len;
}

/* A vendor request on the control endpoint. */
static void control(adapter_t *ad, struct usbd_urb *urb) {
    uint8_t *p = urb->addr;
    int      in = (urb->flags & URB_DIR_IN) != 0;

    urb->done = 0;
    if (ad->lose_ctrl > 0) {
        ad->lose_ctrl--;
        urb->status = USBD_STATUS_CMP_ERR | USBD_STATUS_TIMEOUT;
        return;
    }
    urb->status = USBD_STATUS_CMP_ERR | USBD_STATUS_STALL;
    if (ad->desc.kind != FAKE_GSUSB) return;
    if (urb->rtype != (USB_TYPE_VENDOR | USB_RECIPIENT_INTERFACE) || urb->index != 0) return;

    switch (urb->request) {
        case 0: /* host format */
            if (in || urb->len != 4) return;
            break;
        case 5: /* device configuration */
            if (!in || urb->len < 12 || ad->desc.stall_config) return;
            memset(p, 0, 12);
            p[3] = (uint8_t)(ad->desc.channels - 1);
            put32(p + 4, 2); /* firmware version */
            put32(p + 8, 1); /* hardware version */
            urb->done = 12;
            break;
        case 4: { /* bit-timing constants */
            const uint32_t v[10] = {ad->desc.features, ad->desc.fclk, 1, 16, 1, 8, 4, 1, 1024, 1};

            if (!in || urb->len < 40 || urb->value >= ad->desc.channels) return;
            for (unsigned i = 0; i < 10; i++) put32(p + 4 * i, v[i]);
            urb->done = 40;
            break;
        }
        case 1: /* bit timing */
            if (in || urb->len != 20 || urb->value >= ad->desc.channels) return;
            if (ad->st.started) misuse(__LINE__); /* only allowed while stopped */
            for (unsigned i = 0; i < 5; i++) ad->st.bittiming[i] = get32(p + 4 * i);
            break;
        case 2: { /* mode */
            uint32_t mode, flags;

            if (in || urb->len != 8 || urb->value >= ad->desc.channels) return;
            mode = get32(p);
            flags = get32(p + 4);
            if (mode == 0) {
                ad->st.started = 0;
                ad->st.resets++;
                ad->inq_n = 0;
                ad->st.held_echoes = 0;
            } else if (mode == 1) {
                if (flags & ~ad->desc.features) return;
                ad->st.started = 1;
                ad->st.starts++;
                ad->st.mode_flags = flags;
            } else {
                return;
            }
            break;
        }
        default:
            return;
    }
    urb->status = USBD_STATUS_CMP;
    if (!in) urb->done = urb->len;
}

/* A frame from the host on the bulk OUT endpoint. */
static void bulk_out(adapter_t *ad, struct usbd_urb *urb) {
    if (ad->fail_out > 0) {
        ad->fail_out--;
        urb->status = USBD_STATUS_CMP_ERR;
        urb->done = 0;
        return;
    }
    urb->status = USBD_STATUS_CMP;
    urb->done = urb->len;
    if (urb->len != FRAME_LEN || !ad->st.started) {
        misuse(__LINE__);
        return;
    }
    if (ad->st.sent < MAX_PACKETS) memcpy(ad->sent[ad->st.sent], urb->addr, FRAME_LEN);
    ad->st.sent++;
    /* The frame went out on the bus: it comes back with the host's echo id. */
    if (ad->hold) {
        if (ad->st.held_echoes < MAX_PACKETS) {
            memcpy(ad->held[ad->st.held_echoes].bytes, urb->addr, FRAME_LEN);
            ad->held[ad->st.held_echoes++].len = FRAME_LEN;
        } else {
            misuse(__LINE__);
        }
    } else {
        queue_in(ad, urb->addr, FRAME_LEN);
        deliver(ad);
    }
}

static void *stack_thread(void *arg) {
    (void)arg;
    pthread_mutex_lock(&fk.lock);
    for (;;) {
        job_t                  job;
        usbd_device_instance_t inst;

        while (fk.jcount == 0 && !fk.stop) {
            fk.busy = 0;
            pthread_cond_broadcast(&fk.idle);
            pthread_cond_wait(&fk.wake, &fk.lock);
        }
        if (fk.stop) break;
        job = fk.jobs[fk.jhead];
        fk.jhead = (fk.jhead + 1) % MAX_JOBS;
        fk.jcount--;
        fk.busy = 1;

        memset(&inst, 0, sizeof(inst));
        inst.devno = job.ad->devno;
        inst.ident.vendor = job.ad->desc.vid;
        inst.ident.device = job.ad->desc.pid;
        inst.ident.dclass = job.ad->ifdesc[job.iface].bInterfaceClass;
        inst.config = 1;
        inst.iface = job.iface;

        if (job.kind == JOB_COMPLETE) {
            struct usbd_urb *urb = job.urb;
            usbd_done_t      func = urb->func;

            urb->pending = 0; /* the callback may submit it again */
            pthread_mutex_unlock(&fk.lock);
            if (func != NULL) func(urb, urb->pipe, urb->handle);
        } else {
            pthread_mutex_unlock(&fk.lock);
            if (job.kind == JOB_INSERT) fk.funcs.insertion(&the_connection, &inst);
            else fk.funcs.removal(&the_connection, &inst);
        }
        pthread_mutex_lock(&fk.lock);
    }
    fk.busy = 0;
    pthread_cond_broadcast(&fk.idle);
    pthread_mutex_unlock(&fk.lock);
    return NULL;
}

static adapter_t *adapter_at(int index) {
    return (index >= 0 && (unsigned)index < fk.nad) ? &fk.ad[index] : NULL;
}

/* --- controls for the tests ------------------------------------------------ */

fake_adapter_desc_t fake_candlelight(const char *serial) {
    return (fake_adapter_desc_t){
        .kind = FAKE_GSUSB,
        .vid = 0x1d50,
        .pid = 0x606f,
        .manufacturer = "simulated",
        .product = "gs_usb adapter",
        .serial = serial,
        .channels = 1,
        .features = 0x33, /* listen-only, loopback, hardware timestamps, identify */
        .fclk = 48000000,
    };
}

void fake_usb_reset(void) {
    pthread_mutex_lock(&fk.lock);
    if (fk.connected) misuse(__LINE__);
    memset(fk.ad, 0, sizeof(fk.ad));
    fk.nad = 0;
    fk.jcount = 0;
    fk.lose_cancelled = 0;
    fk.misuse = 0;
    pthread_mutex_unlock(&fk.lock);
}

int fake_usb_plug(const fake_adapter_desc_t *desc) {
    adapter_t *ad;
    int        index;

    pthread_mutex_lock(&fk.lock);
    if (fk.nad == MAX_ADAPTERS) {
        pthread_mutex_unlock(&fk.lock);
        return -1;
    }
    index = (int)fk.nad++;
    ad = &fk.ad[index];
    memset(ad, 0, sizeof(*ad));
    ad->desc = *desc;
    ad->devno = (uint8_t)(index + 1);
    ad->st.present = 1;
    ad->dev.ad = ad;
    for (unsigned i = 0; i < 3; i++) ad->pipes[i].ad = ad;
    ad->pipes[1].ep = 0x81;
    ad->pipes[2].ep = 0x02;
    ad->ddesc.idVendor = desc->vid;
    ad->ddesc.idProduct = desc->pid;
    ad->ddesc.iManufacturer = desc->manufacturer != NULL ? 1 : 0;
    ad->ddesc.iProduct = desc->product != NULL ? 2 : 0;
    ad->ddesc.iSerialNumber = desc->serial != NULL ? 3 : 0;
    if (desc->kind == FAKE_GSUSB) {
        ad->nifaces = 2; /* CAN, then firmware update */
        ad->ifdesc[0].bInterfaceClass = 0xff;
        ad->ifdesc[1].bInterfaceNumber = 1;
        ad->ifdesc[1].bInterfaceClass = 0xfe;
        ad->epdesc[0].endpoint = (usbd_endpoint_descriptor_t){7, USB_DESC_ENDPOINT, 0x81, USB_ATTRIB_BULK, 64};
        ad->epdesc[1].endpoint = (usbd_endpoint_descriptor_t){7, USB_DESC_ENDPOINT, 0x02, USB_ATTRIB_BULK, 64};
    } else {
        ad->nifaces = 1;
        ad->ifdesc[0].bInterfaceClass = 0x03;
        ad->epdesc[0].endpoint = (usbd_endpoint_descriptor_t){7, USB_DESC_ENDPOINT, 0x81, 0x03, 8};
    }
    if (fk.connected) announce(ad);
    pthread_mutex_unlock(&fk.lock);
    return index;
}

void fake_usb_unplug(int adapter) {
    adapter_t *ad;

    pthread_mutex_lock(&fk.lock);
    ad = adapter_at(adapter);
    if (ad != NULL && ad->st.present) {
        ad->st.present = 0;
        ad->st.started = 0;
        ad->inq_n = 0;
        if (fk.connected) push_job(JOB_REMOVE, ad, 0, NULL);
        flush_delayed(ad);
        for (unsigned i = 0; i < ad->nwaiting; i++) {
            if (fk.lose_cancelled) {
                /* Stays pending for good; using it again is a mistake. */
                if (fk.nlost < sizeof(fk.lost) / sizeof(fk.lost[0])) fk.lost[fk.nlost++] = ad->waiting[i];
                continue;
            }
            ad->waiting[i]->status = USBD_STATUS_ABORTED;
            ad->waiting[i]->done = 0;
            push_job(JOB_COMPLETE, ad, 0, ad->waiting[i]);
        }
        ad->nwaiting = 0;
        ad->st.in_pending = 0;
    }
    pthread_mutex_unlock(&fk.lock);
}

void fake_usb_lose_cancelled(int lose) {
    pthread_mutex_lock(&fk.lock);
    fk.lose_cancelled = lose;
    pthread_mutex_unlock(&fk.lock);
}

void fake_usb_return_lost(void) {
    pthread_mutex_lock(&fk.lock);
    for (unsigned i = 0; i < fk.nlost; i++) {
        fk.lost[i]->status = USBD_STATUS_ABORTED;
        fk.lost[i]->done = 0;
        push_job(JOB_COMPLETE, fk.lost[i]->pipe->ad, 0, fk.lost[i]);
    }
    fk.nlost = 0;
    pthread_mutex_unlock(&fk.lock);
}

void fake_usb_settle(void) {
    pthread_mutex_lock(&fk.lock);
    while (fk.connected && (fk.jcount > 0 || fk.busy)) pthread_cond_wait(&fk.idle, &fk.lock);
    pthread_mutex_unlock(&fk.lock);
}

void fake_adapter_get(int adapter, fake_adapter_state_t *state) {
    adapter_t *ad;

    memset(state, 0, sizeof(*state));
    pthread_mutex_lock(&fk.lock);
    ad = adapter_at(adapter);
    if (ad != NULL) *state = ad->st;
    pthread_mutex_unlock(&fk.lock);
}

int fake_bus_sent(int adapter, unsigned n, uint8_t wire[20]) {
    adapter_t *ad;
    int        ok = 0;

    pthread_mutex_lock(&fk.lock);
    ad = adapter_at(adapter);
    if (ad != NULL && n < ad->st.sent && n < MAX_PACKETS) {
        memcpy(wire, ad->sent[n], FRAME_LEN);
        ok = 1;
    }
    pthread_mutex_unlock(&fk.lock);
    return ok;
}

void fake_bus_inject_raw(int adapter, const uint8_t *bytes, unsigned len) {
    adapter_t *ad;

    pthread_mutex_lock(&fk.lock);
    ad = adapter_at(adapter);
    if (ad != NULL && ad->st.started) {
        queue_in(ad, bytes, len);
        deliver(ad);
    }
    pthread_mutex_unlock(&fk.lock);
}

void fake_bus_inject(int adapter, uint32_t can_id, uint8_t dlc, const uint8_t *data) {
    uint8_t wire[FRAME_LEN] = {0};

    put32(wire, 0xffffffffu); /* not an echo */
    put32(wire + 4, can_id);
    wire[8] = dlc;
    if (data != NULL) memcpy(wire + 12, data, dlc > 8 ? 8 : dlc);
    fake_bus_inject_raw(adapter, wire, FRAME_LEN);
}

void fake_adapter_hold_echoes(int adapter, int hold) {
    adapter_t *ad;

    pthread_mutex_lock(&fk.lock);
    ad = adapter_at(adapter);
    if (ad != NULL) {
        ad->hold = hold;
        if (!hold) {
            for (unsigned i = 0; i < ad->st.held_echoes; i++) queue_in(ad, ad->held[i].bytes, ad->held[i].len);
            ad->st.held_echoes = 0;
            deliver(ad);
        }
    }
    pthread_mutex_unlock(&fk.lock);
}

void fake_adapter_hold_out(int adapter, int hold) {
    adapter_t       *ad;
    struct usbd_urb *urb;

    pthread_mutex_lock(&fk.lock);
    ad = adapter_at(adapter);
    if (ad != NULL) {
        ad->hold_out = hold;
        while (!hold && (urb = take_waiting(ad, &ad->pipes[2])) != NULL) {
            bulk_out(ad, urb);
            push_job(JOB_COMPLETE, ad, 0, urb);
        }
    }
    pthread_mutex_unlock(&fk.lock);
}

void fake_adapter_delay_out_completions(int adapter, int delay) {
    adapter_t *ad;

    pthread_mutex_lock(&fk.lock);
    ad = adapter_at(adapter);
    if (ad != NULL) {
        ad->delay_out = delay;
        if (!delay) flush_delayed(ad);
    }
    pthread_mutex_unlock(&fk.lock);
}

void fake_adapter_fail_out(int adapter, unsigned count) {
    adapter_t *ad;

    pthread_mutex_lock(&fk.lock);
    ad = adapter_at(adapter);
    if (ad != NULL) ad->fail_out = count;
    pthread_mutex_unlock(&fk.lock);
}

void fake_adapter_lose_requests(int adapter, unsigned count) {
    adapter_t *ad;

    pthread_mutex_lock(&fk.lock);
    ad = adapter_at(adapter);
    if (ad != NULL) ad->lose_ctrl = count;
    pthread_mutex_unlock(&fk.lock);
}

void fake_adapter_busy(int adapter, unsigned count) {
    adapter_t *ad;

    pthread_mutex_lock(&fk.lock);
    ad = adapter_at(adapter);
    if (ad != NULL) ad->busy_attach = count;
    pthread_mutex_unlock(&fk.lock);
}

unsigned fake_usb_misuse_line(void) {
    return first_misuse_line;
}

unsigned fake_usb_misuse(void) {
    unsigned n;

    pthread_mutex_lock(&fk.lock);
    n = fk.misuse;
    pthread_mutex_unlock(&fk.lock);
    return n;
}

unsigned fake_usb_live_allocations(void) {
    unsigned n;

    pthread_mutex_lock(&fk.lock);
    n = fk.live;
    pthread_mutex_unlock(&fk.lock);
    return n;
}

/* --- the USB client library interface -------------------------------------- */

int usbd_connect(usbd_connect_parm_t *parm, struct usbd_connection **connection) {
    pthread_mutex_lock(&fk.lock);
    if (fk.connected || parm->funcs == NULL || parm->funcs->insertion == NULL || parm->funcs->removal == NULL) {
        misuse(__LINE__);
        pthread_mutex_unlock(&fk.lock);
        return EINVAL;
    }
    fk.funcs = *parm->funcs;
    fk.connected = 1;
    fk.stop = 0;
    fk.busy = 0;
    fk.jhead = fk.jcount = 0;
    for (unsigned i = 0; i < fk.nad; i++) {
        if (fk.ad[i].st.present) announce(&fk.ad[i]);
    }
    pthread_create(&fk.thread, NULL, stack_thread, NULL);
    *connection = &the_connection;
    pthread_mutex_unlock(&fk.lock);
    return EOK;
}

int usbd_disconnect(struct usbd_connection *connection) {
    (void)connection;
    pthread_mutex_lock(&fk.lock);
    if (!fk.connected) {
        misuse(__LINE__);
        pthread_mutex_unlock(&fk.lock);
        return EINVAL;
    }
    fk.stop = 1;
    pthread_cond_signal(&fk.wake);
    pthread_mutex_unlock(&fk.lock);
    pthread_join(fk.thread, NULL);

    pthread_mutex_lock(&fk.lock);
    /* Completions that were never delivered die with the connection. */
    for (unsigned i = 0; i < fk.jcount; i++) {
        job_t *job = &fk.jobs[(fk.jhead + i) % MAX_JOBS];
        if (job->kind == JOB_COMPLETE) job->urb->pending = 0;
    }
    fk.jcount = 0;
    fk.connected = 0;
    for (unsigned i = 0; i < fk.nlost; i++) fk.lost[i]->pending = 0;
    fk.nlost = 0;
    for (unsigned i = 0; i < fk.nad; i++) {
        adapter_t *ad = &fk.ad[i];
        if (ad->st.attached || ad->nwaiting > 0) misuse(__LINE__); /* the client should have let go */
        for (unsigned k = 0; k < ad->nwaiting; k++) ad->waiting[k]->pending = 0;
        for (unsigned k = 0; k < ad->ndelayed; k++) ad->delayed[k]->pending = 0;
        ad->ndelayed = 0;
        ad->nwaiting = 0;
        ad->st.attached = 0;
    }
    pthread_mutex_unlock(&fk.lock);
    return EOK;
}

int usbd_attach(struct usbd_connection *connection, usbd_device_instance_t *instance, size_t extra,
                struct usbd_device **device) {
    int rc = ENODEV;

    (void)connection;
    (void)extra;
    pthread_mutex_lock(&fk.lock);
    for (unsigned i = 0; i < fk.nad; i++) {
        adapter_t *ad = &fk.ad[i];

        if (ad->devno != instance->devno || !ad->st.present) continue;
        if (ad->st.attached) {
            rc = EBUSY;
        } else if (ad->busy_attach > 0) {
            ad->busy_attach--;
            rc = EBUSY;
        } else {
            ad->st.attached = 1;
            ad->st.attaches++;
            *device = &ad->dev;
            rc = EOK;
        }
        break;
    }
    pthread_mutex_unlock(&fk.lock);
    return rc;
}

int usbd_detach(struct usbd_device *device) {
    adapter_t *ad = device->ad;

    pthread_mutex_lock(&fk.lock);
    if (!ad->st.attached) misuse(__LINE__);
    for (unsigned i = 0; i < 3; i++) {
        if (ad->pipes[i].open) misuse(__LINE__); /* pipes are closed first */
    }
    ad->st.attached = 0;
    pthread_mutex_unlock(&fk.lock);
    return EOK;
}

int usbd_open_pipe(struct usbd_device *device, usbd_descriptors_t *desc, struct usbd_pipe **pipe) {
    adapter_t        *ad = device->ad;
    struct usbd_pipe *p = NULL;
    int               rc = EOK;

    pthread_mutex_lock(&fk.lock);
    if (!ad->st.present) rc = ENODEV;
    else if ((void *)desc == (void *)&ad->ddesc) p = &ad->pipes[0];
    else if (desc == &ad->epdesc[0]) p = &ad->pipes[1];
    else if (desc == &ad->epdesc[1]) p = &ad->pipes[2];
    else rc = EINVAL;
    if (p != NULL && p->open) rc = EBUSY;
    if (rc == EOK) {
        p->open = 1;
        *pipe = p;
    } else if (rc != ENODEV) {
        misuse(__LINE__);
    }
    pthread_mutex_unlock(&fk.lock);
    return rc;
}

int usbd_close_pipe(struct usbd_pipe *pipe) {
    adapter_t *ad = pipe->ad;

    pthread_mutex_lock(&fk.lock);
    if (!pipe->open) misuse(__LINE__);
    for (unsigned i = 0; i < ad->nwaiting; i++) {
        if (ad->waiting[i]->pipe == pipe) misuse(__LINE__); /* abort the pipe before closing it */
    }
    pipe->open = 0;
    pthread_mutex_unlock(&fk.lock);
    return EOK;
}

int usbd_abort_pipe(struct usbd_pipe *pipe) {
    adapter_t       *ad = pipe->ad;
    struct usbd_urb *cancelled[MAX_WAITING];
    unsigned         n = 0, kept = 0;

    pthread_mutex_lock(&fk.lock);
    for (unsigned i = 0; i < ad->nwaiting; i++) {
        struct usbd_urb *urb = ad->waiting[i];

        if (urb->pipe == pipe) {
            urb->status = USBD_STATUS_ABORTED;
            urb->done = 0;
            urb->pending = 0;
            cancelled[n++] = urb;
        } else {
            ad->waiting[kept++] = urb;
        }
    }
    ad->nwaiting = kept;
    count_in_pending(ad);
    if (pipe == &ad->pipes[2]) flush_delayed(ad);
    pthread_mutex_unlock(&fk.lock);
    /* Completed inside the call, on the caller's thread. */
    for (unsigned i = 0; i < n; i++) {
        if (cancelled[i]->func != NULL) cancelled[i]->func(cancelled[i], pipe, cancelled[i]->handle);
    }
    return EOK;
}

struct usbd_urb *usbd_alloc_urb(struct usbd_urb *link) {
    struct usbd_urb *urb = calloc(1, sizeof(*urb));

    (void)link;
    pthread_mutex_lock(&fk.lock);
    if (urb != NULL) fk.live++;
    pthread_mutex_unlock(&fk.lock);
    return urb;
}

struct usbd_urb *usbd_free_urb(struct usbd_urb *urb) {
    pthread_mutex_lock(&fk.lock);
    if (!fk.connected) misuse(__LINE__); /* its memory went with the connection */
    for (unsigned i = 0; i < fk.nlost;) {
        /* The stack forgot this one: nothing will touch it again. */
        if (fk.lost[i] == urb) fk.lost[i] = fk.lost[--fk.nlost];
        else i++;
    }
    for (unsigned a = 0; a < fk.nad; a++) {
        for (unsigned i = 0; i < fk.ad[a].nwaiting; i++) {
            if (fk.ad[a].waiting[i] == urb) misuse(__LINE__); /* still with the adapter */
        }
        for (unsigned i = 0; i < fk.ad[a].ndelayed; i++) {
            if (fk.ad[a].delayed[i] == urb) misuse(__LINE__);
        }
    }
    for (unsigned i = 0; i < fk.jcount; i++) {
        job_t *job = &fk.jobs[(fk.jhead + i) % MAX_JOBS];
        if (job->kind == JOB_COMPLETE && job->urb == urb) misuse(__LINE__); /* its completion is still to come */
    }
    fk.live--;
    pthread_mutex_unlock(&fk.lock);
    free(urb);
    return NULL;
}

void *usbd_alloc(size_t size) {
    void *p = malloc(size);

    pthread_mutex_lock(&fk.lock);
    if (p != NULL) fk.live++;
    pthread_mutex_unlock(&fk.lock);
    return p;
}

void usbd_free(void *ptr) {
    pthread_mutex_lock(&fk.lock);
    if (!fk.connected) misuse(__LINE__);
    fk.live--;
    pthread_mutex_unlock(&fk.lock);
    free(ptr);
}

int usbd_setup_vendor(struct usbd_urb *urb, uint32_t flags, uint16_t request, uint16_t rtype, uint16_t value,
                      uint16_t index, void *addr, uint32_t len) {
    int rc = EOK;

    pthread_mutex_lock(&fk.lock);
    if (urb->pending) {
        misuse(__LINE__);
        rc = EBUSY;
    } else {
        urb->flags = flags;
        urb->request = request;
        urb->rtype = rtype;
        urb->value = value;
        urb->index = index;
        urb->addr = addr;
        urb->len = len;
    }
    pthread_mutex_unlock(&fk.lock);
    return rc;
}

int usbd_setup_bulk(struct usbd_urb *urb, uint32_t flags, void *addr, uint32_t len) {
    int rc = EOK;

    pthread_mutex_lock(&fk.lock);
    if (urb->pending) {
        misuse(__LINE__);
        rc = EBUSY;
    } else {
        urb->flags = flags;
        urb->addr = addr;
        urb->len = len;
    }
    pthread_mutex_unlock(&fk.lock);
    return rc;
}

int usbd_io(struct usbd_urb *urb, struct usbd_pipe *pipe, usbd_done_t func, void *handle, uint32_t timeout) {
    adapter_t *ad;
    int        rc = EOK;

    (void)timeout;
    pthread_mutex_lock(&fk.lock);
    if (pipe == NULL || !pipe->open || urb->pending) {
        misuse(__LINE__);
        pthread_mutex_unlock(&fk.lock);
        return EINVAL;
    }
    ad = pipe->ad;
    if (!ad->st.present) {
        pthread_mutex_unlock(&fk.lock);
        return ENODEV;
    }
    urb->func = func;
    urb->handle = handle;
    urb->pipe = pipe;
    if (pipe->ep == 0) {
        control(ad, urb); /* synchronous: the driver passes no callback here */
        if (func != NULL) misuse(__LINE__);
    } else if (pipe->ep == 0x02) {
        if (!(urb->flags & URB_DIR_OUT)) misuse(__LINE__);
        urb->pending = 1;
        if (ad->hold_out && ad->nwaiting < MAX_WAITING) {
            ad->waiting[ad->nwaiting++] = urb;
        } else if (ad->delay_out && ad->ndelayed < MAX_WAITING) {
            bulk_out(ad, urb);
            ad->delayed[ad->ndelayed++] = urb;
        } else {
            bulk_out(ad, urb);
            push_job(JOB_COMPLETE, ad, 0, urb);
        }
    } else {
        if (!(urb->flags & URB_DIR_IN) || ad->nwaiting == MAX_WAITING) {
            misuse(__LINE__);
            rc = EINVAL;
        } else {
            urb->pending = 1;
            ad->waiting[ad->nwaiting++] = urb;
            deliver(ad);
        }
    }
    pthread_mutex_unlock(&fk.lock);
    return rc;
}

int usbd_urb_status(struct usbd_urb *urb, uint32_t *status, uint32_t *length) {
    *status = urb->status;
    *length = urb->done;
    return (urb->status & USBD_URB_STATUS_MASK) == USBD_STATUS_CMP ? EOK : EIO;
}

usbd_descriptors_t *usbd_parse_descriptors(struct usbd_device *device, struct usbd_desc_node *root, uint8_t type,
                                           int index, struct usbd_desc_node **node) {
    adapter_t *ad = device->ad;
    unsigned   iface = (unsigned)((usbd_interface_descriptor_t *)root - ad->ifdesc);
    unsigned   count = 0;

    if (type != USB_DESC_ENDPOINT || iface >= ad->nifaces) return NULL;
    if (ad->desc.kind == FAKE_GSUSB) count = iface == 0 ? 2 : 0;
    else count = 1;
    if (index < 0 || (unsigned)index >= count) return NULL;
    *node = (struct usbd_desc_node *)&ad->epdesc[index];
    return &ad->epdesc[index];
}

char *usbd_string(struct usbd_device *device, uint8_t index, int langid) {
    const fake_adapter_desc_t *d = &device->ad->desc;

    if (langid != 0x0409) {
        pthread_mutex_lock(&fk.lock);
        misuse(__LINE__);
        pthread_mutex_unlock(&fk.lock);
    }
    switch (index) {
        case 1:
            return (char *)d->manufacturer;
        case 2:
            return (char *)d->product;
        case 3:
            return (char *)d->serial;
        default:
            return NULL;
    }
}

usbd_device_descriptor_t *usbd_device_descriptor(struct usbd_device *device, struct usbd_desc_node **node) {
    *node = (struct usbd_desc_node *)&device->ad->ddesc;
    return &device->ad->ddesc;
}

usbd_string_descriptor_t *usbd_languages_descriptor(struct usbd_device *device, struct usbd_desc_node **node) {
    static usbd_string_descriptor_t langs = {4, 3, {0x0409}};

    (void)device;
    *node = (struct usbd_desc_node *)&langs;
    return &langs;
}

usbd_interface_descriptor_t *usbd_interface_descriptor(struct usbd_device *device, uint8_t config, uint8_t iface,
                                                       uint8_t alternate, struct usbd_desc_node **node) {
    adapter_t *ad = device->ad;

    (void)config;
    (void)alternate;
    if (iface >= ad->nifaces) return NULL;
    *node = (struct usbd_desc_node *)&ad->ifdesc[iface];
    return &ad->ifdesc[iface];
}
