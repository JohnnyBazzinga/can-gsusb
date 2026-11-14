/*
 * Copyright 2026 can-gsusb contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * Transport-neutral CAN frame. Everything between a transport (USB adapter,
 * virtual loopback) and the libcan glue is expressed in this type, so the
 * protocol code has no QNX dependency and can be unit-tested on the host.
 */
#ifndef CAN_GSUSB_CAN_FRAME_H
#define CAN_GSUSB_CAN_FRAME_H

#include <stdint.h>

#define GCAN_MAX_DLEN 8u

#define GCAN_FLAG_EFF 0x01u /* 29-bit identifier */
#define GCAN_FLAG_RTR 0x02u /* remote transmission request */
#define GCAN_FLAG_ERR 0x04u /* error report from the controller, not bus data */

#define GCAN_SFF_MASK 0x000007FFu
#define GCAN_EFF_MASK 0x1FFFFFFFu

typedef struct gcan_frame {
    uint32_t id;       /* identifier without flag bits, or error class if ERR */
    uint32_t ts_us;    /* receive timestamp in microseconds, 0 if unknown */
    uint8_t  flags;    /* GCAN_FLAG_* */
    uint8_t  len;      /* 0..8 */
    uint8_t  data[GCAN_MAX_DLEN];
} gcan_frame_t;

/*
 * Error classes carried in gcan_frame_t.id when GCAN_FLAG_ERR is set. The
 * values are the ones gs_usb firmware puts on the wire.
 */
#define GCAN_ERR_TX_TIMEOUT 0x001u
#define GCAN_ERR_LOSTARB    0x002u
#define GCAN_ERR_CRTL       0x004u /* controller state, detail in data[1] */
#define GCAN_ERR_PROT       0x008u /* protocol violation, detail in data[2] */
#define GCAN_ERR_TRX        0x010u
#define GCAN_ERR_ACK        0x020u
#define GCAN_ERR_BUSOFF     0x040u
#define GCAN_ERR_BUSERROR   0x080u
#define GCAN_ERR_RESTARTED  0x100u

/* data[1] when GCAN_ERR_CRTL is set */
#define GCAN_ERR_CRTL_RX_OVERFLOW 0x01u
#define GCAN_ERR_CRTL_TX_OVERFLOW 0x02u
#define GCAN_ERR_CRTL_RX_WARNING  0x04u
#define GCAN_ERR_CRTL_TX_WARNING  0x08u
#define GCAN_ERR_CRTL_RX_PASSIVE  0x10u
#define GCAN_ERR_CRTL_TX_PASSIVE  0x20u

/* data[2] when GCAN_ERR_PROT is set */
#define GCAN_ERR_PROT_BIT   0x01u
#define GCAN_ERR_PROT_FORM  0x02u
#define GCAN_ERR_PROT_STUFF 0x04u
#define GCAN_ERR_PROT_BIT0  0x08u
#define GCAN_ERR_PROT_BIT1  0x10u

#endif
