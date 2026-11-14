/*
 * Copyright 2026 can-gsusb contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * Wire format of the gs_usb protocol spoken by candleLight-compatible
 * USB-CAN adapters. All multi-byte fields are little-endian. The functions
 * here only read and write byte buffers, so they build and run on any host.
 */
#ifndef CAN_GSUSB_PROTO_H
#define CAN_GSUSB_PROTO_H

#include <stddef.h>
#include <stdint.h>

#include "bittiming.h"
#include "can_frame.h"

/* Vendor requests, sent to the interface on the control endpoint. */
enum {
    GSUSB_REQ_HOST_FORMAT   = 0,
    GSUSB_REQ_BITTIMING     = 1,
    GSUSB_REQ_MODE          = 2,
    GSUSB_REQ_BERR          = 3,
    GSUSB_REQ_BT_CONST      = 4,
    GSUSB_REQ_DEVICE_CONFIG = 5,
    GSUSB_REQ_TIMESTAMP     = 6,
    GSUSB_REQ_IDENTIFY      = 7,
};

#define GSUSB_HOST_FORMAT_MAGIC 0x0000BEEFu

#define GSUSB_MODE_RESET 0u
#define GSUSB_MODE_START 1u

/* Feature bits reported in BT_CONST; the same bits are used as MODE flags. */
#define GSUSB_FEATURE_LISTEN_ONLY    (1u << 0)
#define GSUSB_FEATURE_LOOP_BACK      (1u << 1)
#define GSUSB_FEATURE_TRIPLE_SAMPLE  (1u << 2)
#define GSUSB_FEATURE_ONE_SHOT       (1u << 3)
#define GSUSB_FEATURE_HW_TIMESTAMP   (1u << 4)
#define GSUSB_FEATURE_IDENTIFY       (1u << 5)
#define GSUSB_FEATURE_FD             (1u << 8)
#define GSUSB_FEATURE_BERR_REPORTING (1u << 12)

/* Flag bits inside can_id on the wire. */
#define GSUSB_ID_EFF 0x80000000u
#define GSUSB_ID_RTR 0x40000000u
#define GSUSB_ID_ERR 0x20000000u

/* echo_id of a frame that was received from the bus (not a TX echo). */
#define GSUSB_ECHO_ID_RX 0xFFFFFFFFu

#define GSUSB_HOST_FRAME_LEN    20u /* classic CAN, no timestamp */
#define GSUSB_HOST_FRAME_TS_LEN 24u /* classic CAN with hardware timestamp */
#define GSUSB_BITTIMING_LEN     20u
#define GSUSB_MODE_LEN          8u
#define GSUSB_BT_CONST_LEN      40u
#define GSUSB_DEVICE_CONFIG_LEN 12u
#define GSUSB_HOST_FORMAT_LEN   4u

typedef struct gsusb_device_config {
    uint8_t  channels;   /* number of CAN channels on the adapter */
    uint32_t sw_version;
    uint32_t hw_version;
} gsusb_device_config_t;

typedef struct gsusb_bt_const {
    uint32_t   features;
    bt_const_t limits;
} gsusb_bt_const_t;

void gsusb_encode_host_format(uint8_t out[GSUSB_HOST_FORMAT_LEN]);
void gsusb_encode_mode(uint8_t out[GSUSB_MODE_LEN], uint32_t mode, uint32_t flags);
void gsusb_encode_bittiming(uint8_t out[GSUSB_BITTIMING_LEN], const bt_t *bt);

/* Returns 0, or -1 if the buffer is too short. */
int gsusb_decode_device_config(const uint8_t *in, size_t len, gsusb_device_config_t *cfg);
int gsusb_decode_bt_const(const uint8_t *in, size_t len, gsusb_bt_const_t *btc);

/* Writes GSUSB_HOST_FRAME_LEN bytes. Returns -1 if the frame is not valid. */
int gsusb_encode_host_frame(uint8_t out[GSUSB_HOST_FRAME_LEN], uint32_t echo_id,
                            uint8_t channel, const gcan_frame_t *frame);

/*
 * Decodes one host frame. `len` is the number of bytes the adapter sent; a
 * frame of GSUSB_HOST_FRAME_TS_LEN or more carries a timestamp. Returns 0,
 * or -1 if the buffer is too short or the length code is out of range.
 */
int gsusb_decode_host_frame(const uint8_t *in, size_t len, uint32_t *echo_id,
                            uint8_t *channel, gcan_frame_t *frame);

#endif
