/*
 * Copyright 2026 can-gsusb contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * Host-side unit tests for the hardware-independent parts of the driver.
 * Build and run with `make test`; no QNX SDP is needed.
 */
#include <stdio.h>
#include <string.h>

#include "bittiming.h"
#include "can_frame.h"
#include "frame_ring.h"
#include "gsusb_proto.h"
#include "mid.h"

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

/* Limits of the bxCAN controller in the STM32F072 used by candleLight. */
static const bt_const_t CANDLELIGHT = {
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

static void test_bittiming_common_rates(void) {
    static const uint32_t rates[] = {10000, 20000, 50000, 100000, 125000, 250000, 500000, 800000, 1000000};
    for (size_t i = 0; i < sizeof(rates) / sizeof(rates[0]); i++) {
        bt_t bt;
        memset(&bt, 0, sizeof(bt));
        CHECK_EQ(bt_calc(&CANDLELIGHT, rates[i], 0, &bt), 0);
        uint32_t tq = 1 + bt.prop_seg + bt.phase_seg1 + bt.phase_seg2;
        /* The values must reproduce the requested rate exactly. */
        CHECK_EQ((uint64_t)bt.brp * tq * rates[i], CANDLELIGHT.fclk);
        CHECK(bt.prop_seg + bt.phase_seg1 >= CANDLELIGHT.tseg1_min);
        CHECK(bt.prop_seg + bt.phase_seg1 <= CANDLELIGHT.tseg1_max);
        CHECK(bt.phase_seg2 >= CANDLELIGHT.tseg2_min);
        CHECK(bt.phase_seg2 <= CANDLELIGHT.tseg2_max);
        CHECK(bt.sjw >= 1 && bt.sjw <= CANDLELIGHT.sjw_max && bt.sjw <= bt.phase_seg2);
        /* Within 5 points of the default 87.5 % sample point. */
        CHECK(bt.sample_point >= 825 && bt.sample_point <= 925);
        CHECK_EQ(bt_validate(&CANDLELIGHT, &bt), 0);
        CHECK_EQ(bt.bitrate, rates[i]);
    }
}

static void test_bittiming_500k_exact(void) {
    bt_t bt;
    CHECK_EQ(bt_calc(&CANDLELIGHT, 500000, 875, &bt), 0);
    /* 48 MHz / (6 * 16 tq) = 500 kbit/s, sample point 14/16 = 87.5 % */
    CHECK_EQ(bt.brp, 6);
    CHECK_EQ(bt.prop_seg + bt.phase_seg1, 13);
    CHECK_EQ(bt.phase_seg2, 2);
    CHECK_EQ(bt.sample_point, 875);
}

static void test_bittiming_rejects(void) {
    bt_t bt;
    bt_const_t zero;
    memset(&zero, 0, sizeof(zero));
    CHECK_EQ(bt_calc(&CANDLELIGHT, 0, 0, &bt), -1);
    CHECK_EQ(bt_calc(&CANDLELIGHT, 7000000, 0, &bt), -1); /* too fast */
    CHECK_EQ(bt_calc(&CANDLELIGHT, 333333, 0, &bt), -1);  /* not an exact divisor */
    CHECK_EQ(bt_calc(&CANDLELIGHT, 500000, 1000, &bt), -1);
    CHECK_EQ(bt_calc(&zero, 500000, 0, &bt), -1);

    CHECK_EQ(bt_calc(&CANDLELIGHT, 500000, 0, &bt), 0);
    bt.phase_seg2 = 9; /* above tseg2_max */
    CHECK_EQ(bt_validate(&CANDLELIGHT, &bt), -1);
    CHECK_EQ(bt_calc(&CANDLELIGHT, 500000, 0, &bt), 0);
    bt.brp = 2000;
    CHECK_EQ(bt_validate(&CANDLELIGHT, &bt), -1);
    CHECK_EQ(bt_calc(&CANDLELIGHT, 500000, 0, &bt), 0);
    bt.sjw = 0;
    CHECK_EQ(bt_validate(&CANDLELIGHT, &bt), -1);
}

static void test_proto_control_messages(void) {
    uint8_t buf[GSUSB_BT_CONST_LEN];
    bt_t bt = {.prop_seg = 6, .phase_seg1 = 7, .phase_seg2 = 2, .sjw = 1, .brp = 6};

    gsusb_encode_host_format(buf);
    CHECK_EQ(buf[0], 0xEF);
    CHECK_EQ(buf[1], 0xBE);
    CHECK_EQ(buf[2], 0);
    CHECK_EQ(buf[3], 0);

    gsusb_encode_mode(buf, GSUSB_MODE_START, GSUSB_FEATURE_LISTEN_ONLY | GSUSB_FEATURE_HW_TIMESTAMP);
    CHECK_EQ(buf[0], 1);
    CHECK_EQ(buf[4], 0x11);
    CHECK_EQ(buf[5], 0);

    gsusb_encode_bittiming(buf, &bt);
    CHECK_EQ(buf[0], 6);
    CHECK_EQ(buf[4], 7);
    CHECK_EQ(buf[8], 2);
    CHECK_EQ(buf[12], 1);
    CHECK_EQ(buf[16], 6);
}

static void test_proto_decode_config(void) {
    /* icount = 1 means two channels; versions are little-endian */
    static const uint8_t cfg_raw[GSUSB_DEVICE_CONFIG_LEN] = {0, 0, 0, 1, 2, 0, 0, 0, 0x34, 0x12, 0, 0};
    uint8_t btc_raw[GSUSB_BT_CONST_LEN];
    gsusb_device_config_t cfg;
    gsusb_bt_const_t btc;

    CHECK_EQ(gsusb_decode_device_config(cfg_raw, sizeof(cfg_raw), &cfg), 0);
    CHECK_EQ(cfg.channels, 2);
    CHECK_EQ(cfg.sw_version, 2);
    CHECK_EQ(cfg.hw_version, 0x1234);
    CHECK_EQ(gsusb_decode_device_config(cfg_raw, sizeof(cfg_raw) - 1, &cfg), -1);

    memset(btc_raw, 0, sizeof(btc_raw));
    btc_raw[0] = 0x13;                                             /* features */
    btc_raw[4] = 0x00, btc_raw[5] = 0x6C, btc_raw[6] = 0xDC, btc_raw[7] = 0x02; /* 48 MHz */
    btc_raw[8] = 1, btc_raw[12] = 16, btc_raw[16] = 1, btc_raw[20] = 8;
    btc_raw[24] = 4, btc_raw[28] = 1, btc_raw[32] = 0x00, btc_raw[33] = 0x04, btc_raw[36] = 1;
    CHECK_EQ(gsusb_decode_bt_const(btc_raw, sizeof(btc_raw), &btc), 0);
    CHECK_EQ(btc.features, 0x13);
    CHECK_EQ(btc.limits.fclk, 48000000);
    CHECK_EQ(btc.limits.tseg1_max, 16);
    CHECK_EQ(btc.limits.tseg2_max, 8);
    CHECK_EQ(btc.limits.sjw_max, 4);
    CHECK_EQ(btc.limits.brp_max, 1024);
    CHECK_EQ(btc.limits.brp_inc, 1);
    CHECK_EQ(gsusb_decode_bt_const(btc_raw, 39, &btc), -1);
}

static void test_proto_frame_roundtrip(void) {
    uint8_t wire[GSUSB_HOST_FRAME_TS_LEN];
    gcan_frame_t in, out;
    uint32_t echo;
    uint8_t channel;

    /* standard data frame */
    memset(&in, 0, sizeof(in));
    in.id = 0x123;
    in.len = 3;
    in.data[0] = 0xAA, in.data[1] = 0xBB, in.data[2] = 0xCC;
    CHECK_EQ(gsusb_encode_host_frame(wire, 7, 0, &in), 0);
    CHECK_EQ(wire[0], 7);
    CHECK_EQ(wire[4], 0x23);
    CHECK_EQ(wire[5], 0x01);
    CHECK_EQ(wire[7], 0x00);
    CHECK_EQ(wire[8], 3);
    CHECK_EQ(wire[12], 0xAA);
    CHECK_EQ(gsusb_decode_host_frame(wire, GSUSB_HOST_FRAME_LEN, &echo, &channel, &out), 0);
    CHECK_EQ(echo, 7);
    CHECK_EQ(channel, 0);
    CHECK_EQ(out.id, 0x123);
    CHECK_EQ(out.flags, 0);
    CHECK_EQ(out.len, 3);
    CHECK(memcmp(out.data, in.data, 3) == 0);
    CHECK_EQ(out.ts_us, 0);

    /* extended frame keeps all 29 bits and sets the EFF bit on the wire */
    memset(&in, 0, sizeof(in));
    in.id = 0x1ABCDEF0;
    in.flags = GCAN_FLAG_EFF;
    in.len = 8;
    for (int i = 0; i < 8; i++) in.data[i] = (uint8_t)(i + 1);
    CHECK_EQ(gsusb_encode_host_frame(wire, 0, 1, &in), 0);
    CHECK_EQ(wire[7], 0x9A);
    CHECK_EQ(wire[9], 1);
    CHECK_EQ(gsusb_decode_host_frame(wire, GSUSB_HOST_FRAME_LEN, &echo, &channel, &out), 0);
    CHECK_EQ(out.id, 0x1ABCDEF0);
    CHECK_EQ(out.flags, GCAN_FLAG_EFF);
    CHECK_EQ(channel, 1);
    CHECK(memcmp(out.data, in.data, 8) == 0);

    /* remote frame carries a length but no payload */
    memset(&in, 0, sizeof(in));
    in.id = 0x7FF;
    in.flags = GCAN_FLAG_RTR;
    in.len = 4;
    in.data[0] = 0x55;
    CHECK_EQ(gsusb_encode_host_frame(wire, 0, 0, &in), 0);
    CHECK_EQ(wire[7], 0x40);
    CHECK_EQ(wire[12], 0);
    CHECK_EQ(gsusb_decode_host_frame(wire, GSUSB_HOST_FRAME_LEN, &echo, &channel, &out), 0);
    CHECK_EQ(out.flags, GCAN_FLAG_RTR);
    CHECK_EQ(out.len, 4);

    /* an out-of-range standard id is masked, not leaked into flag bits */
    memset(&in, 0, sizeof(in));
    in.id = 0xFFFFFFFF;
    CHECK_EQ(gsusb_encode_host_frame(wire, 0, 0, &in), 0);
    CHECK_EQ(wire[4], 0xFF);
    CHECK_EQ(wire[5], 0x07);
    CHECK_EQ(wire[6], 0);
    CHECK_EQ(wire[7], 0);
}

static void test_proto_frame_edges(void) {
    uint8_t wire[GSUSB_HOST_FRAME_TS_LEN];
    gcan_frame_t f, out;
    uint32_t echo;
    uint8_t channel;

    memset(&f, 0, sizeof(f));
    f.len = 9;
    CHECK_EQ(gsusb_encode_host_frame(wire, 0, 0, &f), -1);
    f.len = 0;
    f.flags = GCAN_FLAG_ERR;
    CHECK_EQ(gsusb_encode_host_frame(wire, 0, 0, &f), -1);

    /* received frame with hardware timestamp */
    memset(wire, 0, sizeof(wire));
    wire[0] = wire[1] = wire[2] = wire[3] = 0xFF; /* echo id: received */
    wire[4] = 0x01;
    wire[8] = 1;
    wire[12] = 0x42;
    wire[20] = 0x40, wire[21] = 0x42, wire[22] = 0x0F; /* 1 000 000 us */
    CHECK_EQ(gsusb_decode_host_frame(wire, GSUSB_HOST_FRAME_TS_LEN, &echo, &channel, &out), 0);
    CHECK_EQ(echo, GSUSB_ECHO_ID_RX);
    CHECK_EQ(out.ts_us, 1000000);
    CHECK_EQ(out.data[0], 0x42);

    /* error report: bus-off, flagged as ERR with the class in id */
    memset(wire, 0, sizeof(wire));
    wire[4] = 0x40;
    wire[7] = 0x20;
    wire[8] = 8;
    CHECK_EQ(gsusb_decode_host_frame(wire, GSUSB_HOST_FRAME_LEN, &echo, &channel, &out), 0);
    CHECK_EQ(out.flags, GCAN_FLAG_ERR);
    CHECK_EQ(out.id, GCAN_ERR_BUSOFF);

    /* truncated buffer and invalid length code are rejected */
    CHECK_EQ(gsusb_decode_host_frame(wire, GSUSB_HOST_FRAME_LEN - 1, &echo, &channel, &out), -1);
    wire[8] = 9;
    CHECK_EQ(gsusb_decode_host_frame(wire, GSUSB_HOST_FRAME_LEN, &echo, &channel, &out), -1);
}

static void test_ring(void) {
    frame_ring_t ring;
    gcan_frame_t f, out;

    CHECK(frame_ring_init(&ring, 0) != 0);
    CHECK_EQ(frame_ring_init(&ring, 3), 0);
    CHECK_EQ(frame_ring_pop(&ring, &out), 0);

    memset(&f, 0, sizeof(f));
    for (uint32_t i = 1; i <= 3; i++) {
        f.id = i;
        CHECK_EQ(frame_ring_push(&ring, &f), 0);
    }
    /* a fourth frame pushes out the oldest one */
    f.id = 4;
    CHECK_EQ(frame_ring_push(&ring, &f), 1);
    CHECK_EQ(frame_ring_take_dropped(&ring), 1);
    CHECK_EQ(frame_ring_take_dropped(&ring), 0);

    for (uint32_t i = 2; i <= 4; i++) {
        CHECK_EQ(frame_ring_pop(&ring, &out), 1);
        CHECK_EQ(out.id, i);
    }
    CHECK_EQ(frame_ring_pop(&ring, &out), 0);

    /* keeps FIFO order across the wrap point */
    for (uint32_t round = 0; round < 10; round++) {
        f.id = 100 + round;
        CHECK_EQ(frame_ring_push(&ring, &f), 0);
        f.id = 200 + round;
        CHECK_EQ(frame_ring_push(&ring, &f), 0);
        CHECK_EQ(frame_ring_pop(&ring, &out), 1);
        CHECK_EQ(out.id, 100 + round);
        CHECK_EQ(frame_ring_pop(&ring, &out), 1);
        CHECK_EQ(out.id, 200 + round);
    }
    frame_ring_destroy(&ring);
}

static void test_mid(void) {
    CHECK_EQ(mid_from_id(0x123, 0), 0x123u << 18);
    CHECK_EQ(mid_to_id(0x123u << 18, 0), 0x123);
    CHECK_EQ(mid_from_id(0x7FF, 0), 0x1FFC0000);
    CHECK_EQ(mid_from_id(0xFFF, 0), 0x1FFC0000); /* masked to 11 bits */
    CHECK_EQ(mid_from_id(0x1ABCDEF0, 1), 0x1ABCDEF0);
    CHECK_EQ(mid_to_id(0xFFFFFFFF, 1), 0x1FFFFFFF);

    /* filter 0 accepts anything; a full filter needs an exact match */
    CHECK(mid_accepts(0, 0, 0x1FFFFFFF));
    CHECK(mid_accepts(0x100u << 18, 0xFFFFFFFF, 0x100u << 18));
    CHECK(!mid_accepts(0x100u << 18, 0xFFFFFFFF, 0x101u << 18));
    /* mask on the top 8 id bits accepts 0x100..0x107 */
    CHECK(mid_accepts(0x100u << 18, 0x7F8u << 18, 0x107u << 18));
    CHECK(!mid_accepts(0x100u << 18, 0x7F8u << 18, 0x108u << 18));
}

int main(void) {
    test_bittiming_common_rates();
    test_bittiming_500k_exact();
    test_bittiming_rejects();
    test_proto_control_messages();
    test_proto_decode_config();
    test_proto_frame_roundtrip();
    test_proto_frame_edges();
    test_ring();
    test_mid();

    printf("%d checks, %d failed\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
