/*
 * Copyright 2026 can-gsusb contributors
 * SPDX-License-Identifier: Apache-2.0
 */
#include "gsusb_proto.h"

#include <string.h>

static void put_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v);
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

static uint32_t get_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

void gsusb_encode_host_format(uint8_t out[GSUSB_HOST_FORMAT_LEN]) {
    put_le32(out, GSUSB_HOST_FORMAT_MAGIC);
}

void gsusb_encode_mode(uint8_t out[GSUSB_MODE_LEN], uint32_t mode, uint32_t flags) {
    put_le32(out, mode);
    put_le32(out + 4, flags);
}

void gsusb_encode_bittiming(uint8_t out[GSUSB_BITTIMING_LEN], const bt_t *bt) {
    put_le32(out, bt->prop_seg);
    put_le32(out + 4, bt->phase_seg1);
    put_le32(out + 8, bt->phase_seg2);
    put_le32(out + 12, bt->sjw);
    put_le32(out + 16, bt->brp);
}

int gsusb_decode_device_config(const uint8_t *in, size_t len, gsusb_device_config_t *cfg) {
    if (len < GSUSB_DEVICE_CONFIG_LEN) return -1;
    /* byte 3 holds the channel count minus one */
    cfg->channels = (uint8_t)(in[3] + 1u);
    cfg->sw_version = get_le32(in + 4);
    cfg->hw_version = get_le32(in + 8);
    return 0;
}

int gsusb_decode_bt_const(const uint8_t *in, size_t len, gsusb_bt_const_t *btc) {
    if (len < GSUSB_BT_CONST_LEN) return -1;
    btc->features = get_le32(in);
    btc->limits.fclk = get_le32(in + 4);
    btc->limits.tseg1_min = get_le32(in + 8);
    btc->limits.tseg1_max = get_le32(in + 12);
    btc->limits.tseg2_min = get_le32(in + 16);
    btc->limits.tseg2_max = get_le32(in + 20);
    btc->limits.sjw_max = get_le32(in + 24);
    btc->limits.brp_min = get_le32(in + 28);
    btc->limits.brp_max = get_le32(in + 32);
    btc->limits.brp_inc = get_le32(in + 36);
    return 0;
}

int gsusb_encode_host_frame(uint8_t out[GSUSB_HOST_FRAME_LEN], uint32_t echo_id,
                            uint8_t channel, const gcan_frame_t *frame) {
    uint32_t id;

    if (frame->len > GCAN_MAX_DLEN) return -1;
    if (frame->flags & GCAN_FLAG_ERR) return -1; /* error frames are never sent */

    if (frame->flags & GCAN_FLAG_EFF) {
        id = (frame->id & GCAN_EFF_MASK) | GSUSB_ID_EFF;
    } else {
        id = frame->id & GCAN_SFF_MASK;
    }
    if (frame->flags & GCAN_FLAG_RTR) id |= GSUSB_ID_RTR;

    memset(out, 0, GSUSB_HOST_FRAME_LEN);
    put_le32(out, echo_id);
    put_le32(out + 4, id);
    out[8] = frame->len;
    out[9] = channel;
    /* out[10] flags and out[11] reserved stay zero for classic CAN */
    if (!(frame->flags & GCAN_FLAG_RTR)) memcpy(out + 12, frame->data, frame->len);
    return 0;
}

int gsusb_decode_host_frame(const uint8_t *in, size_t len, uint32_t *echo_id,
                            uint8_t *channel, gcan_frame_t *frame) {
    uint32_t id;

    if (len < GSUSB_HOST_FRAME_LEN) return -1;
    if (in[8] > GCAN_MAX_DLEN) return -1;

    memset(frame, 0, sizeof(*frame));
    *echo_id = get_le32(in);
    id = get_le32(in + 4);
    frame->len = in[8];
    *channel = in[9];

    if (id & GSUSB_ID_ERR) {
        frame->flags = GCAN_FLAG_ERR;
        frame->id = id & GCAN_EFF_MASK;
    } else if (id & GSUSB_ID_EFF) {
        frame->flags = GCAN_FLAG_EFF;
        frame->id = id & GCAN_EFF_MASK;
    } else {
        frame->id = id & GCAN_SFF_MASK;
    }
    if (id & GSUSB_ID_RTR) frame->flags |= GCAN_FLAG_RTR;

    memcpy(frame->data, in + 12, GCAN_MAX_DLEN);
    if (len >= GSUSB_HOST_FRAME_TS_LEN) frame->ts_us = get_le32(in + 20);
    return 0;
}
