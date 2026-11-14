/*
 * Copyright 2026 can-gsusb contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * Helpers shared by the example clients. They use only the standard QNX
 * CAN client interface (sys/can_dcmd.h), so they work with any QNX CAN
 * driver that offers raw-frame mailboxes, not just can-gsusb.
 */
#ifndef CAN_GSUSB_TOOLS_CANIO_H
#define CAN_GSUSB_TOOLS_CANIO_H

#include <stdint.h>
#include <sys/can_dcmd.h>

#define CANIO_SID_SHIFT 18u
#define CANIO_SID_MAX   0x7FFu
#define CANIO_EID_MAX   0x1FFFFFFFu

/* A QNX MID holds an 11-bit identifier in bits 18..28, a 29-bit one in bits 0..28. */
static inline uint32_t canio_mid(uint32_t id, int extended) {
    return extended ? (id & CANIO_EID_MAX) : ((id & CANIO_SID_MAX) << CANIO_SID_SHIFT);
}

static inline uint32_t canio_id(const struct can_msg *msg) {
    return msg->ext.is_extended_mid ? (msg->mid & CANIO_EID_MAX) : ((msg->mid >> CANIO_SID_SHIFT) & CANIO_SID_MAX);
}

#endif
