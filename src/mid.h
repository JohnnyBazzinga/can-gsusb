/*
 * Copyright 2026 can-gsusb contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * Conversion between CAN identifiers and the "MID" value used by QNX CAN
 * clients (canctl, CAN_MSG.mid).
 *
 * The layout follows the QNX can-mcp2515 reference driver so that existing
 * client code and canctl behave the same with this driver: a MID is the
 * 29-bit arbitration field, which puts an 11-bit standard identifier in
 * bits 18..28 and a 29-bit extended identifier in bits 0..28.
 */
#ifndef CAN_GSUSB_MID_H
#define CAN_GSUSB_MID_H

#include <stdint.h>

#include "can_frame.h"

#define MID_SID_SHIFT 18u
#define MID_SID_MASK  (GCAN_SFF_MASK << MID_SID_SHIFT)
#define MID_EID_MASK  GCAN_EFF_MASK

static inline uint32_t mid_from_id(uint32_t id, int extended) {
    return extended ? (id & GCAN_EFF_MASK) : ((id & GCAN_SFF_MASK) << MID_SID_SHIFT);
}

static inline uint32_t mid_to_id(uint32_t mid, int extended) {
    return extended ? (mid & GCAN_EFF_MASK) : ((mid >> MID_SID_SHIFT) & GCAN_SFF_MASK);
}

/*
 * Acceptance test for a receive mailbox: every bit set in `mfilter` must
 * match between the frame's MID and the mailbox MID. A filter of 0 accepts
 * everything.
 */
static inline int mid_accepts(uint32_t mailbox_mid, uint32_t mfilter, uint32_t frame_mid) {
    return ((mailbox_mid ^ frame_mid) & mfilter & MID_EID_MASK) == 0;
}

#endif
