/*
 * Copyright 2026 can-gsusb contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * Host-side tests of the gs_usb transport (src/transport_gsusb.c) against a
 * simulated USB stack and simulated adapters (tests/fake_usb). They check
 * the driver's own logic: start-up sequence, flow control, hot-plug,
 * adapter selection, clean-up. They cannot show that a real adapter or the
 * real USB stack behaves like the simulation. Run with `make test`.
 */
#include <errno.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "bittiming.h"
#include "can_frame.h"
#include "fake_usb.h"
#include "gsusb_proto.h"
#include "log.h"
#include "transport.h"

#ifndef EOK
#define EOK 0
#endif

static int failures;
static int checks;

#define CHECK(cond)                                                              \
    do {                                                                         \
        checks++;                                                                \
        if (!(cond)) {                                                           \
            failures++;                                                          \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);               \
        }                                                                        \
    } while (0)

#define CHECK_EQ(a, b)                                                           \
    do {                                                                         \
        unsigned long long a_ = (unsigned long long)(a);                         \
        unsigned long long b_ = (unsigned long long)(b);                         \
        checks++;                                                                \
        if (a_ != b_) {                                                          \
            failures++;                                                          \
            printf("FAIL %s:%d: %s == %s (got %llu, expected %llu)\n", __FILE__, \
                   __LINE__, #a, #b, a_, b_);                                    \
        }                                                                        \
    } while (0)

/* --- what the transport reports -------------------------------------------- */

static pthread_mutex_t rec_lock = PTHREAD_MUTEX_INITIALIZER;
static struct {
    unsigned     link_up, link_down, tx_ready, nrx;
    gcan_frame_t rx[256];
    unsigned     log_errors, log_warnings;
} rec;

/* The driver's log, counted; shown with TEST_VERBOSE=1. */
int log_init(int verbosity, int to_stderr) {
    (void)verbosity;
    (void)to_stderr;
    return 0;
}

void log_write(int severity, const char *fmt, ...) {
    pthread_mutex_lock(&rec_lock);
    if (severity == SLOG2_ERROR) rec.log_errors++;
    if (severity == SLOG2_WARNING) rec.log_warnings++;
    pthread_mutex_unlock(&rec_lock);
    if (getenv("TEST_VERBOSE") != NULL) {
        va_list ap;

        va_start(ap, fmt);
        fprintf(stderr, "    log[%d] ", severity);
        vfprintf(stderr, fmt, ap);
        fputc('\n', stderr);
        va_end(ap);
    }
}

static void on_rx(void *ctx, const gcan_frame_t *frame) {
    (void)ctx;
    pthread_mutex_lock(&rec_lock);
    if (rec.nrx < sizeof(rec.rx) / sizeof(rec.rx[0])) rec.rx[rec.nrx] = *frame;
    rec.nrx++;
    pthread_mutex_unlock(&rec_lock);
}

static void on_tx_ready(void *ctx) {
    (void)ctx;
    pthread_mutex_lock(&rec_lock);
    rec.tx_ready++;
    pthread_mutex_unlock(&rec_lock);
}

static void on_link(void *ctx, int up) {
    (void)ctx;
    pthread_mutex_lock(&rec_lock);
    if (up) rec.link_up++;
    else rec.link_down++;
    pthread_mutex_unlock(&rec_lock);
}

static const transport_events_t EVENTS = {.rx = on_rx, .tx_ready = on_tx_ready, .link = on_link};

#define REC(field) rec_get(&rec.field)
static unsigned rec_get(const unsigned *field) {
    unsigned v;

    pthread_mutex_lock(&rec_lock);
    v = *field;
    pthread_mutex_unlock(&rec_lock);
    return v;
}

static const char *current_test = "";

static void begin(const char *name) {
    current_test = name;
    if (getenv("TEST_VERBOSE") != NULL) fprintf(stderr, "== %s\n", name);
    fake_usb_reset();
    pthread_mutex_lock(&rec_lock);
    memset(&rec, 0, sizeof(rec));
    pthread_mutex_unlock(&rec_lock);
}

static transport_cfg_t default_cfg(void) {
    transport_cfg_t cfg;

    memset(&cfg, 0, sizeof(cfg));
    cfg.bitrate = 500000;
    return cfg;
}

/* Creates and starts the transport, then waits for the stack's callbacks. */
static transport_t *start(const transport_cfg_t *cfg) {
    transport_t *t = transport_gsusb_create(cfg, &EVENTS, NULL);

    CHECK(t != NULL);
    if (t == NULL) return NULL;
    CHECK_EQ(t->start(t), EOK);
    fake_usb_settle();
    return t;
}

/* Destroys the transport and checks that nothing was left behind or misused. */
static void finish(transport_t *t) {
    if (t != NULL) t->destroy(t);
    CHECK_EQ(fake_usb_live_allocations(), 0);
    CHECK_EQ(fake_usb_misuse(), 0);
    if (fake_usb_misuse() != 0) printf("     in \"%s\": fake_usbdi.c line %u\n", current_test, fake_usb_misuse_line());
}

static fake_adapter_state_t state(int adapter) {
    fake_adapter_state_t st;

    fake_adapter_get(adapter, &st);
    return st;
}

static gcan_frame_t frame(uint32_t id, uint8_t flags, uint8_t len, uint8_t first) {
    gcan_frame_t f;

    memset(&f, 0, sizeof(f));
    f.id = id;
    f.flags = flags;
    f.len = len;
    for (unsigned i = 0; i < len && i < GCAN_MAX_DLEN; i++) f.data[i] = (uint8_t)(first + i);
    return f;
}

static uint32_t le32(const uint8_t *p) {
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

/* --- tests ----------------------------------------------------------------- */

static void test_start_and_stop(void) {
    fake_adapter_desc_t  desc = fake_candlelight("A1");
    transport_cfg_t      cfg = default_cfg();
    transport_info_t     info;
    fake_adapter_state_t st;
    bt_const_t           limits = {48000000, 1, 16, 1, 8, 4, 1, 1024, 1};
    bt_t                 want;
    transport_t         *t;
    int                  a;

    begin("start and stop");
    a = fake_usb_plug(&desc);
    t = start(&cfg);
    st = state(a);
    CHECK_EQ(st.attached, 1);
    CHECK_EQ(st.attaches, 1); /* the firmware-update interface does not attach again */
    CHECK_EQ(st.started, 1);
    CHECK_EQ(st.starts, 1);
    CHECK_EQ(st.resets, 1); /* stopped before bit timing was written */
    CHECK_EQ(st.mode_flags, 0);
    CHECK_EQ(st.in_pending, 4);
    CHECK_EQ(bt_calc(&limits, 500000, 0, &want), 0);
    CHECK_EQ(st.bittiming[0], want.prop_seg);
    CHECK_EQ(st.bittiming[1], want.phase_seg1);
    CHECK_EQ(st.bittiming[2], want.phase_seg2);
    CHECK_EQ(st.bittiming[3], want.sjw);
    CHECK_EQ(st.bittiming[4], want.brp);
    CHECK_EQ(REC(link_up), 1);
    CHECK_EQ(REC(link_down), 0);
    CHECK_EQ(REC(log_errors), 0);

    t->get_info(t, &info);
    CHECK_EQ(info.link_up, 1);
    CHECK_EQ(info.have_timing, 1);
    CHECK_EQ(info.limits.fclk, 48000000);
    CHECK_EQ(info.timing.bitrate, 500000);
    CHECK(strstr(info.description, "1d50:606f") != NULL);
    CHECK(strstr(info.description, "serial A1") != NULL);

    finish(t);
    st = state(a);
    CHECK_EQ(st.started, 0); /* taken off the bus */
    CHECK_EQ(st.attached, 0);
    CHECK_EQ(st.in_pending, 0);
}

static void test_start_without_adapter(void) {
    transport_cfg_t  cfg = default_cfg();
    fake_adapter_desc_t desc = fake_candlelight("LATE");
    transport_info_t info;
    gcan_frame_t     f = frame(0x100, 0, 1, 0);
    transport_t     *t;
    int              a;

    begin("start without an adapter, plug one in later");
    t = start(&cfg);
    CHECK_EQ(REC(link_up), 0);
    CHECK_EQ(t->send(t, &f), ENETDOWN);
    t->get_info(t, &info);
    CHECK_EQ(info.link_up, 0);
    CHECK(strstr(info.description, "not attached") != NULL);

    a = fake_usb_plug(&desc);
    fake_usb_settle();
    CHECK_EQ(REC(link_up), 1);
    CHECK_EQ(state(a).started, 1);
    CHECK_EQ(t->send(t, &f), EOK);
    fake_usb_settle();
    CHECK_EQ(state(a).sent, 1);
    finish(t);
}

static void test_transmit(void) {
    fake_adapter_desc_t desc = fake_candlelight("TX");
    transport_cfg_t     cfg = default_cfg();
    gcan_frame_t        f;
    uint8_t             wire[20];
    transport_t        *t;
    unsigned            ready;
    int                 a;

    begin("transmit");
    a = fake_usb_plug(&desc);
    t = start(&cfg);

    f = frame(0x123, 0, 3, 0xA0);
    ready = REC(tx_ready);
    CHECK_EQ(t->send(t, &f), EOK);
    fake_usb_settle();
    CHECK_EQ(state(a).sent, 1);
    CHECK(fake_bus_sent(a, 0, wire));
    CHECK_EQ(le32(wire), 0);         /* echo id: the first free slot */
    CHECK_EQ(le32(wire + 4), 0x123); /* identifier, no flag bits */
    CHECK_EQ(wire[8], 3);            /* length */
    CHECK_EQ(wire[9], 0);            /* channel */
    CHECK_EQ(wire[12], 0xA0);
    CHECK_EQ(wire[14], 0xA2);
    CHECK_EQ(wire[15], 0);
    CHECK(REC(tx_ready) > ready); /* the echo freed the slot */
    CHECK_EQ(REC(nrx), 0);        /* an echo is not a received frame */

    f = frame(0x18DAF110, GCAN_FLAG_EFF, 8, 1);
    CHECK_EQ(t->send(t, &f), EOK);
    fake_usb_settle();
    CHECK(fake_bus_sent(a, 1, wire));
    CHECK_EQ(le32(wire + 4), 0x98DAF110u); /* bit 31 marks a 29-bit identifier */
    CHECK_EQ(wire[8], 8);
    CHECK_EQ(wire[19], 8);

    f = frame(0x321, GCAN_FLAG_RTR, 4, 0x55);
    CHECK_EQ(t->send(t, &f), EOK);
    fake_usb_settle();
    CHECK(fake_bus_sent(a, 2, wire));
    CHECK_EQ(le32(wire + 4), 0x40000321u); /* bit 30 marks a remote request */
    CHECK_EQ(wire[12], 0);                 /* which carries no data */

    f = frame(0x123, 0, 9, 0);
    CHECK_EQ(t->send(t, &f), EINVAL);
    CHECK_EQ(state(a).sent, 3);
    CHECK_EQ(REC(log_errors), 0);
    finish(t);
}

static void test_receive(void) {
    static const uint8_t data[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    fake_adapter_desc_t  desc = fake_candlelight("RX");
    transport_cfg_t      cfg = default_cfg();
    transport_t         *t;
    int                  a;

    begin("receive");
    a = fake_usb_plug(&desc);
    t = start(&cfg);

    fake_bus_inject(a, 0x7FF, 8, data);
    fake_bus_inject(a, 0x80000000u | 0x1ABCDEF0, 2, data);
    fake_bus_inject(a, 0x40000000u | 0x055, 0, NULL);
    fake_bus_inject(a, 0x20000000u | 0x004, 8, data); /* error report from the controller */
    fake_usb_settle();
    CHECK_EQ(REC(nrx), 4);
    pthread_mutex_lock(&rec_lock);
    CHECK_EQ(rec.rx[0].id, 0x7FF);
    CHECK_EQ(rec.rx[0].flags, 0);
    CHECK_EQ(rec.rx[0].len, 8);
    CHECK(memcmp(rec.rx[0].data, data, 8) == 0);
    CHECK_EQ(rec.rx[1].id, 0x1ABCDEF0);
    CHECK_EQ(rec.rx[1].flags, GCAN_FLAG_EFF);
    CHECK_EQ(rec.rx[1].len, 2);
    CHECK_EQ(rec.rx[2].id, 0x055);
    CHECK_EQ(rec.rx[2].flags, GCAN_FLAG_RTR);
    CHECK_EQ(rec.rx[3].flags, GCAN_FLAG_ERR);
    CHECK_EQ(rec.rx[3].id, 0x004);
    pthread_mutex_unlock(&rec_lock);
    CHECK_EQ(state(a).in_pending, 4); /* every receive URB is waiting again */

    /* More frames at once than there are receive URBs. */
    for (unsigned i = 0; i < 40; i++) fake_bus_inject(a, 0x200 + i, 1, data);
    fake_usb_settle();
    CHECK_EQ(REC(nrx), 44);
    pthread_mutex_lock(&rec_lock);
    for (unsigned i = 0; i < 40; i++) CHECK_EQ(rec.rx[4 + i].id, 0x200 + i); /* in order */
    pthread_mutex_unlock(&rec_lock);
    finish(t);
}

static void test_flow_control(void) {
    fake_adapter_desc_t desc = fake_candlelight("FLOW");
    transport_cfg_t     cfg = default_cfg();
    gcan_frame_t        f = frame(0x100, 0, 1, 0);
    transport_t        *t;
    unsigned            ready;
    int                 a;

    begin("flow control");
    a = fake_usb_plug(&desc);
    t = start(&cfg);

    /* A busy bus: frames are accepted by the adapter but do not go out. */
    fake_adapter_hold_echoes(a, 1);
    for (unsigned i = 0; i < 8; i++) CHECK_EQ(t->send(t, &f), EOK);
    fake_usb_settle();
    CHECK_EQ(t->send(t, &f), EAGAIN); /* all eight slots wait for their echo */
    CHECK_EQ(state(a).sent, 8);
    CHECK_EQ(state(a).held_echoes, 8);

    ready = REC(tx_ready);
    fake_adapter_hold_echoes(a, 0);
    fake_usb_settle();
    CHECK(REC(tx_ready) >= ready + 8);
    for (unsigned i = 0; i < 8; i++) CHECK_EQ(t->send(t, &f), EOK);
    fake_usb_settle();
    CHECK_EQ(state(a).sent, 16);
    CHECK_EQ(REC(nrx), 0);
    finish(t);
}

static void test_echo_before_completion(void) {
    fake_adapter_desc_t desc = fake_candlelight("ORDER");
    transport_cfg_t     cfg = default_cfg();
    gcan_frame_t        f = frame(0x100, 0, 1, 0);
    transport_t        *t;
    unsigned            ready;
    int                 a;

    begin("the echo of a frame arrives before the completion of its URB");
    a = fake_usb_plug(&desc);
    t = start(&cfg);
    fake_adapter_delay_out_completions(a, 1);
    CHECK_EQ(t->send(t, &f), EOK);
    fake_usb_settle(); /* the echo is in; the URB of slot 0 is still with the stack */
    ready = REC(tx_ready);
    for (unsigned i = 0; i < 7; i++) CHECK_EQ(t->send(t, &f), EOK);
    CHECK_EQ(t->send(t, &f), EAGAIN); /* slot 0 is not free yet, whatever its echo says */
    fake_usb_settle();
    CHECK_EQ(state(a).sent, 8);

    fake_adapter_delay_out_completions(a, 0);
    fake_usb_settle();
    CHECK(REC(tx_ready) > ready); /* the completions report the slots free */
    for (unsigned i = 0; i < 8; i++) CHECK_EQ(t->send(t, &f), EOK);
    fake_usb_settle();
    CHECK_EQ(state(a).sent, 16);

    /* Stopped while the stack still holds URBs whose frames were echoed. */
    fake_adapter_delay_out_completions(a, 1);
    for (unsigned i = 0; i < 4; i++) CHECK_EQ(t->send(t, &f), EOK);
    fake_usb_settle();
    finish(t);
}

static void test_transmit_failures(void) {
    fake_adapter_desc_t desc = fake_candlelight("TXERR");
    transport_cfg_t     cfg = default_cfg();
    transport_info_t    info;
    gcan_frame_t        f = frame(0x100, 0, 1, 0);
    transport_t        *t;
    unsigned            ready;
    int                 a;

    begin("frames that fail on the USB link");
    a = fake_usb_plug(&desc);
    t = start(&cfg);
    fake_adapter_fail_out(a, 3);
    ready = REC(tx_ready);
    for (unsigned i = 0; i < 3; i++) CHECK_EQ(t->send(t, &f), EOK);
    fake_usb_settle();
    t->get_info(t, &info);
    CHECK_EQ(info.tx_errors, 3);
    CHECK_EQ(REC(log_warnings), 3);
    CHECK(REC(tx_ready) >= ready + 3); /* the core may send again */
    CHECK_EQ(state(a).sent, 0);
    for (unsigned i = 0; i < 8; i++) CHECK_EQ(t->send(t, &f), EOK); /* no slot was lost */
    fake_usb_settle();
    CHECK_EQ(state(a).sent, 8);

    /*
     * The adapter takes no more frames, and is then unplugged: the frames
     * cancelled by the removal are not reported as transmit errors.
     */
    fake_adapter_hold_out(a, 1);
    for (unsigned i = 0; i < 5; i++) CHECK_EQ(t->send(t, &f), EOK);
    fake_usb_unplug(a);
    fake_usb_settle();
    t->get_info(t, &info);
    CHECK_EQ(info.tx_errors, 3);
    CHECK_EQ(REC(log_warnings), 3);
    CHECK_EQ(REC(link_down), 1);

    /* The same with the adapter still plugged in when the driver stops. */
    a = fake_usb_plug(&desc);
    fake_usb_settle();
    fake_adapter_hold_out(a, 1);
    for (unsigned i = 0; i < 5; i++) CHECK_EQ(t->send(t, &f), EOK);
    finish(t);
    CHECK_EQ(REC(log_warnings), 3);
}

static void test_bad_packets(void) {
    static const uint8_t short_packet[5] = {1, 2, 3, 4, 5};
    uint8_t              bad_length[20] = {0xff, 0xff, 0xff, 0xff, 0, 0, 0, 0, 9};
    fake_adapter_desc_t  desc = fake_candlelight("BAD");
    transport_cfg_t      cfg = default_cfg();
    transport_t         *t;
    int                  a, b;

    begin("malformed packets");
    a = fake_usb_plug(&desc);
    t = start(&cfg);

    fake_bus_inject_raw(a, short_packet, sizeof(short_packet));
    fake_bus_inject_raw(a, bad_length, sizeof(bad_length));
    fake_bus_inject(a, 0x111, 1, short_packet);
    fake_usb_settle();
    CHECK_EQ(REC(nrx), 1); /* the good frame after two bad packets */
    CHECK_EQ(REC(log_warnings), 2);
    CHECK_EQ(state(a).in_pending, 4);

    /* An adapter that sends nothing but rubbish is given up on ... */
    for (unsigned i = 0; i < 40; i++) fake_bus_inject_raw(a, short_packet, sizeof(short_packet));
    fake_usb_settle();
    CHECK_EQ(state(a).in_pending, 0);
    CHECK_EQ(REC(nrx), 1);

    /* ... until it is plugged in again. */
    fake_usb_unplug(a);
    fake_usb_settle();
    b = fake_usb_plug(&desc);
    fake_usb_settle();
    CHECK_EQ(state(b).in_pending, 4);
    /* It starts with a clean record: one bad packet does not count as the ninth. */
    for (unsigned i = 0; i < 4; i++) fake_bus_inject_raw(b, short_packet, sizeof(short_packet));
    fake_usb_settle();
    CHECK_EQ(state(b).in_pending, 4);
    fake_bus_inject(b, 0x112, 1, short_packet);
    fake_usb_settle();
    CHECK_EQ(REC(nrx), 2);
    finish(t);
}

static void test_unplug_replug(void) {
    fake_adapter_desc_t desc = fake_candlelight("PLUG");
    transport_cfg_t     cfg = default_cfg();
    transport_info_t    info;
    gcan_frame_t        f = frame(0x100, 0, 2, 7);
    transport_t        *t;
    unsigned            ready;
    int                 a, b;

    begin("unplug and plug in again");
    a = fake_usb_plug(&desc);
    t = start(&cfg);

    /* Unplugged with frames in the adapter and all receive URBs waiting. */
    fake_adapter_hold_echoes(a, 1);
    for (unsigned i = 0; i < 8; i++) CHECK_EQ(t->send(t, &f), EOK);
    fake_usb_settle();
    ready = REC(tx_ready);
    fake_usb_unplug(a);
    fake_usb_settle();
    CHECK_EQ(REC(link_down), 1);
    CHECK(REC(tx_ready) > ready); /* the core is told to stop waiting for slots */
    CHECK_EQ(state(a).attached, 0);
    CHECK_EQ(t->send(t, &f), ENETDOWN);
    t->get_info(t, &info);
    CHECK_EQ(info.link_up, 0);
    CHECK_EQ(info.tx_errors, 0); /* frames cancelled by the removal are not transmit errors */
    CHECK_EQ(t->set_timing(t, &info.timing), ENETDOWN);

    b = fake_usb_plug(&desc);
    fake_usb_settle();
    CHECK_EQ(REC(link_up), 2);
    CHECK_EQ(state(b).started, 1);
    CHECK_EQ(state(b).in_pending, 4);
    for (unsigned i = 0; i < 8; i++) CHECK_EQ(t->send(t, &f), EOK); /* every slot is free again */
    fake_bus_inject(b, 0x300, 1, f.data);
    fake_usb_settle();
    CHECK_EQ(state(b).sent, 8);
    CHECK_EQ(REC(nrx), 1);
    CHECK_EQ(REC(log_errors), 0);
    finish(t);
}

static void test_stack_keeps_urbs(void) {
    fake_adapter_desc_t desc = fake_candlelight("KEPT");
    transport_cfg_t     cfg = default_cfg();
    gcan_frame_t        f = frame(0x100, 0, 1, 0);
    transport_t        *t;
    int                 a, b;

    begin("USB stack that never returns the URBs of an unplugged adapter");
    fake_usb_lose_cancelled(1);
    a = fake_usb_plug(&desc);
    t = start(&cfg);
    fake_adapter_hold_out(a, 1);
    for (unsigned i = 0; i < 5; i++) CHECK_EQ(t->send(t, &f), EOK); /* five transmit URBs out */
    fake_usb_unplug(a);                                           /* and four receive URBs */
    fake_usb_settle();
    CHECK_EQ(REC(link_down), 1);

    /* The next adapter works with all slots, and no lost URB is submitted again. */
    b = fake_usb_plug(&desc);
    fake_usb_settle();
    CHECK_EQ(REC(link_up), 2);
    CHECK_EQ(REC(log_warnings), 1);
    CHECK_EQ(state(b).in_pending, 4);
    for (unsigned i = 0; i < 8; i++) CHECK_EQ(t->send(t, &f), EOK);
    fake_bus_inject(b, 0x300, 1, f.data);
    fake_usb_settle();
    CHECK_EQ(state(b).sent, 8);
    CHECK_EQ(REC(nrx), 1);
    finish(t);

    begin("USB stack that returns the URBs of an unplugged adapter very late");
    fake_usb_lose_cancelled(1);
    a = fake_usb_plug(&desc);
    t = start(&cfg);
    fake_adapter_hold_out(a, 1);
    for (unsigned i = 0; i < 5; i++) CHECK_EQ(t->send(t, &f), EOK);
    fake_usb_unplug(a);
    fake_usb_settle();
    b = fake_usb_plug(&desc);
    fake_usb_settle();
    fake_adapter_hold_out(b, 1);
    for (unsigned i = 0; i < 8; i++) CHECK_EQ(t->send(t, &f), EOK); /* every slot in use by the new adapter */
    fake_usb_return_lost(); /* the old URBs complete now; they say nothing about the new ones */
    fake_usb_settle();
    CHECK_EQ(t->send(t, &f), EAGAIN);
    CHECK_EQ(state(b).in_pending, 4);
    /*
     * Unplugged again before any traffic: the driver must still know that
     * all twelve URBs of this adapter are out, and replace them.
     */
    fake_usb_unplug(b);
    fake_usb_settle();
    b = fake_usb_plug(&desc);
    fake_usb_settle();
    CHECK_EQ(REC(link_up), 3);
    CHECK_EQ(state(b).in_pending, 4);
    for (unsigned i = 0; i < 8; i++) CHECK_EQ(t->send(t, &f), EOK);
    fake_bus_inject(b, 0x300, 1, f.data);
    fake_usb_settle();
    CHECK_EQ(state(b).sent, 8);
    CHECK_EQ(REC(nrx), 1);
    finish(t);
}

static void test_serial_selection(void) {
    fake_adapter_desc_t first = fake_candlelight("AAA111");
    fake_adapter_desc_t second = fake_candlelight("BBB222");
    transport_cfg_t     cfg = default_cfg();
    gcan_frame_t        f = frame(0x100, 0, 1, 0);
    transport_t        *t;
    int                 a, b;

    begin("two adapters, chosen by serial number");
    a = fake_usb_plug(&first);
    b = fake_usb_plug(&second);
    cfg.usb_serial = "bbb222"; /* letter case does not matter */
    t = start(&cfg);
    CHECK_EQ(REC(link_up), 1);
    CHECK_EQ(state(a).attached, 0);
    CHECK_EQ(state(a).started, 0);
    CHECK_EQ(state(b).started, 1);
    CHECK_EQ(t->send(t, &f), EOK);
    fake_usb_settle();
    CHECK_EQ(state(a).sent, 0);
    CHECK_EQ(state(b).sent, 1);
    fake_usb_unplug(a); /* the other adapter going away changes nothing */
    fake_usb_settle();
    CHECK_EQ(REC(link_down), 0);
    CHECK_EQ(REC(log_errors), 0);
    finish(t);

    begin("two adapters, no serial number given");
    a = fake_usb_plug(&first);
    b = fake_usb_plug(&second);
    cfg.usb_serial = NULL;
    t = start(&cfg);
    CHECK_EQ(REC(link_up), 1);
    CHECK_EQ(state(a).started, 1); /* the first one reported is used */
    CHECK_EQ(state(b).attaches, 0);
    finish(t);

    begin("serial number that no adapter has");
    a = fake_usb_plug(&first);
    cfg.usb_serial = "CCC333";
    t = start(&cfg);
    CHECK_EQ(REC(link_up), 0);
    CHECK_EQ(state(a).attached, 0);
    CHECK_EQ(state(a).started, 0);
    b = fake_usb_plug(&second);
    second.serial = "CCC333";
    b = fake_usb_plug(&second); /* the wanted one arrives later */
    fake_usb_settle();
    CHECK_EQ(REC(link_up), 1);
    CHECK_EQ(state(b).started, 1);
    finish(t);
}

static void test_interface_order(void) {
    fake_adapter_desc_t desc = fake_candlelight("DFU");
    transport_cfg_t     cfg = default_cfg();
    transport_t        *t;
    int                 a;

    begin("firmware-update interface reported first");
    desc.dfu_first = 1;
    a = fake_usb_plug(&desc);
    t = start(&cfg);
    CHECK_EQ(REC(link_up), 1);
    CHECK_EQ(state(a).started, 1);
    CHECK_EQ(REC(log_errors), 0);
    finish(t);
}

static void test_which_devices(void) {
    fake_adapter_desc_t mouse = {.kind = FAKE_OTHER, .vid = 0x80ee, .pid = 0x0021, .product = "tablet"};
    fake_adapter_desc_t unknown = fake_candlelight("ODD");
    transport_cfg_t     cfg = default_cfg();
    transport_t        *t;
    int                 m, u;

    begin("devices that are not known adapters are not touched");
    unknown.vid = 0x1234;
    unknown.pid = 0x5678;
    m = fake_usb_plug(&mouse);
    u = fake_usb_plug(&unknown);
    t = start(&cfg);
    CHECK_EQ(REC(link_up), 0);
    CHECK_EQ(state(m).attaches, 0);
    CHECK_EQ(state(u).attaches, 0);
    finish(t);

    begin("-d names an adapter with an id the driver does not know");
    m = fake_usb_plug(&mouse);
    u = fake_usb_plug(&unknown);
    cfg.usb_vid = 0x1234;
    cfg.usb_pid = 0x5678;
    t = start(&cfg);
    CHECK_EQ(REC(link_up), 1);
    CHECK_EQ(state(m).attaches, 0);
    CHECK_EQ(state(u).started, 1);
    finish(t);

    begin("-d names a device that is not an adapter");
    m = fake_usb_plug(&mouse);
    cfg.usb_vid = 0x80ee;
    cfg.usb_pid = 0x0021;
    t = start(&cfg);
    CHECK_EQ(REC(link_up), 0);
    CHECK_EQ(state(m).attached, 0); /* looked at and let go */
    finish(t);
}

static void test_adapter_refuses(void) {
    fake_adapter_desc_t desc = fake_candlelight("NO");
    transport_cfg_t     cfg = default_cfg();
    transport_t        *t;
    int                 a;

    begin("adapter without listen-only asked to listen only");
    desc.features = 0;
    a = fake_usb_plug(&desc);
    cfg.listen_only = 1;
    t = start(&cfg);
    CHECK_EQ(REC(link_up), 0);
    CHECK_EQ(state(a).started, 0);
    CHECK_EQ(state(a).attached, 0);
    CHECK(REC(log_errors) > 0);
    finish(t);

    begin("listen-only and loopback are passed on as mode flags");
    desc = fake_candlelight("YES");
    a = fake_usb_plug(&desc);
    cfg.hw_loopback = 1;
    t = start(&cfg);
    CHECK_EQ(REC(link_up), 1);
    CHECK_EQ(state(a).mode_flags, 0x3);
    finish(t);

    begin("adapter that does not answer the configuration request");
    desc = fake_candlelight("MUTE");
    desc.stall_config = 1;
    a = fake_usb_plug(&desc);
    cfg = default_cfg();
    t = start(&cfg);
    CHECK_EQ(REC(link_up), 0);
    CHECK_EQ(state(a).attached, 0);
    CHECK(REC(log_errors) > 0);
    finish(t);

    begin("channel the adapter does not have");
    desc = fake_candlelight("ONE");
    a = fake_usb_plug(&desc);
    cfg.channel = 1;
    t = start(&cfg);
    CHECK_EQ(REC(link_up), 0);
    CHECK_EQ(state(a).started, 0);
    finish(t);

    begin("second channel of a two-channel adapter");
    desc = fake_candlelight("TWO");
    desc.channels = 2;
    a = fake_usb_plug(&desc);
    t = start(&cfg);
    CHECK_EQ(REC(link_up), 1);
    CHECK_EQ(state(a).started, 1);
    finish(t);

    begin("bit rate the adapter's clock cannot produce");
    desc = fake_candlelight("CLK");
    desc.fclk = 1000000;
    a = fake_usb_plug(&desc);
    cfg = default_cfg();
    cfg.bitrate = 800000;
    t = start(&cfg);
    CHECK_EQ(REC(link_up), 0);
    CHECK_EQ(state(a).started, 0);
    finish(t);
}

/*
 * Real adapters were seen to leave the first control request after an attach
 * unanswered when an earlier driver instance had used them.
 */
static void test_lost_first_requests(void) {
    fake_adapter_desc_t desc = fake_candlelight("LOST");
    transport_cfg_t     cfg = default_cfg();
    gcan_frame_t        f = frame(0x123, 0, 2, 0x10);
    transport_t        *t;
    int                 a;

    begin("adapter that does not answer the first request");
    a = fake_usb_plug(&desc);
    fake_adapter_lose_requests(a, 1);
    t = start(&cfg);
    CHECK_EQ(REC(link_up), 1);
    CHECK_EQ(state(a).started, 1);
    CHECK_EQ(t->send(t, &f), EOK);
    fake_usb_settle();
    CHECK_EQ(state(a).sent, 1);
    CHECK_EQ(REC(log_errors), 0);
    finish(t);

    begin("adapter that does not answer the first two requests");
    a = fake_usb_plug(&desc);
    fake_adapter_lose_requests(a, 2);
    t = start(&cfg);
    CHECK_EQ(REC(link_up), 1);
    CHECK_EQ(state(a).started, 1);
    CHECK_EQ(REC(log_errors), 0);
    finish(t);

    begin("adapter that answers nothing is given up, and works when plugged in again");
    a = fake_usb_plug(&desc);
    fake_adapter_lose_requests(a, 1000);
    t = start(&cfg);
    CHECK_EQ(REC(link_up), 0);
    CHECK_EQ(state(a).started, 0);
    CHECK_EQ(state(a).attached, 0);
    CHECK(REC(log_errors) > 0);
    fake_usb_unplug(a);
    fake_usb_settle();
    a = fake_usb_plug(&desc);
    fake_usb_settle();
    CHECK_EQ(REC(link_up), 1);
    CHECK_EQ(state(a).started, 1);
    finish(t);
}

static int run_probe(const transport_cfg_t *cfg, char *out, size_t size);

/* Two drivers, each looking for its own adapter, get in each other's way. */
static void test_adapter_busy(void) {
    fake_adapter_desc_t desc = fake_candlelight("BUSY");
    transport_cfg_t     cfg = default_cfg();
    char                out[4096];
    transport_t        *t;
    int                 a;

    begin("adapter another program holds for a moment");
    a = fake_usb_plug(&desc);
    fake_adapter_busy(a, 3);
    t = start(&cfg);
    CHECK_EQ(REC(link_up), 1);
    CHECK_EQ(state(a).started, 1);
    CHECK_EQ(REC(log_errors), 0);
    finish(t);

    begin("adapter another program keeps");
    a = fake_usb_plug(&desc);
    fake_adapter_busy(a, 1000);
    t = start(&cfg);
    CHECK_EQ(REC(link_up), 0);
    CHECK_EQ(state(a).attaches, 0);
    CHECK_EQ(REC(log_errors), 0); /* not a fault: it is someone else's */
    finish(t);

    begin("probe says that an adapter is in use");
    a = fake_usb_plug(&desc);
    fake_adapter_busy(a, 1000);
    CHECK_EQ(run_probe(&cfg, out, sizeof(out)), ENODEV);
    CHECK(strstr(out, "1d50:606f") != NULL);
    CHECK(strstr(out, "in use by another program") != NULL);
    CHECK_EQ(state(a).attaches, 0);
    CHECK_EQ(fake_usb_live_allocations(), 0);
    CHECK_EQ(fake_usb_misuse(), 0);
}

static void test_set_timing(void) {
    fake_adapter_desc_t  desc = fake_candlelight("BT");
    transport_cfg_t      cfg = default_cfg();
    bt_const_t           limits = {48000000, 1, 16, 1, 8, 4, 1, 1024, 1};
    fake_adapter_state_t st;
    gcan_frame_t         f = frame(0x100, 0, 1, 0);
    bt_t                 bt;
    transport_t         *t;
    int                  a, b;

    begin("bit timing changed while running");
    a = fake_usb_plug(&desc);
    t = start(&cfg);
    fake_adapter_hold_echoes(a, 1);
    for (unsigned i = 0; i < 8; i++) CHECK_EQ(t->send(t, &f), EOK);
    fake_usb_settle();

    CHECK_EQ(bt_calc(&limits, 250000, 0, &bt), 0);
    CHECK_EQ(t->set_timing(t, &bt), EOK);
    st = state(a);
    CHECK_EQ(st.resets, 2); /* stopped, reprogrammed (the simulation counts a write while started as misuse) */
    CHECK_EQ(st.starts, 2);
    CHECK_EQ(st.started, 1);
    CHECK_EQ(st.bittiming[4], bt.brp);
    CHECK_EQ(t->send(t, &f), EOK); /* the stop dropped the queued frames and freed the slots */

    bt.brp = 0;
    CHECK_EQ(t->set_timing(t, &bt), EINVAL);
    CHECK_EQ(state(a).resets, 2); /* refused before the adapter was touched */

    /* The timing set by hand survives a re-plug. */
    fake_adapter_hold_echoes(a, 0);
    fake_usb_settle();
    fake_usb_unplug(a);
    fake_usb_settle();
    b = fake_usb_plug(&desc);
    fake_usb_settle();
    CHECK_EQ(bt_calc(&limits, 250000, 0, &bt), 0);
    CHECK_EQ(state(b).bittiming[4], bt.brp);
    finish(t);
}

static void test_destroy_in_flight(void) {
    fake_adapter_desc_t desc = fake_candlelight("BUSY");
    transport_cfg_t     cfg = default_cfg();
    gcan_frame_t        f = frame(0x100, 0, 1, 0);
    transport_t        *t;
    int                 a;

    begin("destroyed with transfers in flight");
    a = fake_usb_plug(&desc);
    t = start(&cfg);
    for (unsigned i = 0; i < 6; i++) (void)t->send(t, &f);
    for (unsigned i = 0; i < 6; i++) fake_bus_inject(a, 0x400 + i, 1, f.data);
    finish(t); /* no settle: completions are still on their way */
    CHECK_EQ(state(a).attached, 0);
}

static struct {
    transport_t *t;
    int          stop;
    unsigned     sent, refused;
} hammer;

static void *hammer_thread(void *arg) {
    gcan_frame_t f = frame(0x100, 0, 8, 0);

    (void)arg;
    while (!__atomic_load_n(&hammer.stop, __ATOMIC_RELAXED)) {
        int rc = hammer.t->send(hammer.t, &f);

        if (rc == EOK) hammer.sent++;
        else hammer.refused++;
        if (rc != EOK) usleep(200);
    }
    return NULL;
}

static void test_hotplug_under_load(void) {
    fake_adapter_desc_t desc = fake_candlelight("LOAD");
    transport_cfg_t     cfg = default_cfg();
    uint8_t             data[8] = {0};
    pthread_t           thread;
    transport_t        *t;
    int                 a;

    begin("unplugged and plugged in again while sending and receiving");
    a = fake_usb_plug(&desc);
    t = start(&cfg);
    memset(&hammer, 0, sizeof(hammer));
    hammer.t = t;
    pthread_create(&thread, NULL, hammer_thread, NULL);
    for (unsigned round = 0; round < 6; round++) {
        for (unsigned i = 0; i < 50; i++) {
            fake_bus_inject(a, 0x500 + i, 8, data);
            if (i % 10 == 0) usleep(300);
        }
        fake_usb_unplug(a);
        fake_usb_settle();
        a = fake_usb_plug(&desc);
        fake_usb_settle();
    }
    __atomic_store_n(&hammer.stop, 1, __ATOMIC_RELAXED);
    pthread_join(thread, NULL);
    fake_usb_settle();
    CHECK(hammer.sent > 0);
    CHECK_EQ(REC(link_up), 7);
    CHECK_EQ(REC(link_down), 6);
    CHECK_EQ(state(a).started, 1);
    CHECK_EQ(state(a).in_pending, 4);
    finish(t);
}

static void test_gone_before_attach(void) {
    fake_adapter_desc_t desc = fake_candlelight("BLINK");
    transport_cfg_t     cfg = default_cfg();
    transport_t        *t;
    int                 a = -1;

    begin("adapters that are gone again before the driver gets to them");
    t = start(&cfg);
    for (unsigned i = 0; i < 12; i++) {
        a = fake_usb_plug(&desc);
        if (i % 3 == 1) usleep(100); /* some are caught half-way through start-up */
        fake_usb_unplug(a);
    }
    fake_usb_settle();
    CHECK_EQ(REC(link_up), REC(link_down)); /* every "up" that was reported was taken back */
    CHECK_EQ(state(a).attached, 0);
    a = fake_usb_plug(&desc);
    fake_usb_settle();
    CHECK_EQ(state(a).started, 1); /* and one that stays works */
    CHECK_EQ(state(a).in_pending, 4);
    finish(t);
}

/* Runs the probe with stdout captured in `out`. */
static int run_probe(const transport_cfg_t *cfg, char *out, size_t size) {
    FILE  *capture = tmpfile();
    int    saved, rc;
    size_t n;

    out[0] = '\0';
    if (capture == NULL) return -1;
    fflush(stdout);
    saved = dup(STDOUT_FILENO);
    dup2(fileno(capture), STDOUT_FILENO);
    rc = transport_gsusb_probe(cfg);
    fflush(stdout);
    dup2(saved, STDOUT_FILENO);
    close(saved);
    rewind(capture);
    n = fread(out, 1, size - 1, capture);
    out[n] = '\0';
    fclose(capture);
    if (getenv("TEST_VERBOSE") != NULL) fprintf(stderr, "%s", out);
    return rc;
}

static void test_probe(void) {
    fake_adapter_desc_t one = fake_candlelight("PROBE1");
    fake_adapter_desc_t two = fake_candlelight("PROBE2");
    fake_adapter_desc_t mouse = {.kind = FAKE_OTHER, .vid = 0x80ee, .pid = 0x0021, .product = "tablet"};
    transport_cfg_t     cfg = default_cfg();
    char                out[4096];
    int                 a, b;

    begin("probe lists adapters and other devices");
    two.channels = 2;
    a = fake_usb_plug(&one);
    b = fake_usb_plug(&two);
    (void)fake_usb_plug(&mouse);
    CHECK_EQ(run_probe(&cfg, out, sizeof(out)), EOK);
    CHECK(strstr(out, "1d50:606f  serial PROBE1") != NULL);
    CHECK(strstr(out, "1d50:606f  serial PROBE2") != NULL);
    CHECK(strstr(out, "1 channel,") != NULL);
    CHECK(strstr(out, "2 channels,") != NULL);
    CHECK(strstr(out, "channel 1: CAN clock 48000000 Hz") != NULL);
    CHECK(strstr(out, "listen-only, loopback") != NULL);
    CHECK(strstr(out, "Other USB devices:") != NULL);
    CHECK(strstr(out, "80ee:0021") != NULL);
    CHECK(strstr(out, "No gs_usb adapter") == NULL);
    CHECK_EQ(state(a).starts, 0); /* a probe starts nothing */
    CHECK_EQ(state(b).attached, 0);
    CHECK_EQ(fake_usb_live_allocations(), 0);
    CHECK_EQ(fake_usb_misuse(), 0);

    begin("probe honours the serial number");
    (void)fake_usb_plug(&one);
    (void)fake_usb_plug(&two);
    cfg.usb_serial = "PROBE2";
    CHECK_EQ(run_probe(&cfg, out, sizeof(out)), EOK);
    CHECK(strstr(out, "serial PROBE1") == NULL);
    CHECK(strstr(out, "serial PROBE2") != NULL);

    begin("probe finds no adapter");
    (void)fake_usb_plug(&mouse);
    cfg.usb_serial = NULL;
    CHECK_EQ(run_probe(&cfg, out, sizeof(out)), ENODEV);
    CHECK(strstr(out, "No gs_usb adapter found.") != NULL);
    CHECK(strstr(out, "80ee:0021") != NULL);
    CHECK_EQ(fake_usb_live_allocations(), 0);
    CHECK_EQ(fake_usb_misuse(), 0);
}

int main(void) {
    test_start_and_stop();
    test_start_without_adapter();
    test_transmit();
    test_receive();
    test_flow_control();
    test_echo_before_completion();
    test_transmit_failures();
    test_bad_packets();
    test_unplug_replug();
    test_stack_keeps_urbs();
    test_serial_selection();
    test_interface_order();
    test_which_devices();
    test_adapter_refuses();
    test_lost_first_requests();
    test_adapter_busy();
    test_set_timing();
    test_destroy_in_flight();
    test_hotplug_under_load();
    test_gone_before_attach();
    test_probe();

    printf("%d checks, %d failed\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
