/*
 * Copyright 2026 can-gsusb contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * CAN bit timing: turn a requested bit rate into segment lengths that fit
 * the limits a controller reports.
 */
#ifndef CAN_GSUSB_BITTIMING_H
#define CAN_GSUSB_BITTIMING_H

#include <stdint.h>

/* Limits of a CAN controller, as reported by the adapter. */
typedef struct bt_const {
    uint32_t fclk;      /* CAN clock in Hz */
    uint32_t tseg1_min; /* prop_seg + phase_seg1 */
    uint32_t tseg1_max;
    uint32_t tseg2_min; /* phase_seg2 */
    uint32_t tseg2_max;
    uint32_t sjw_max;
    uint32_t brp_min;
    uint32_t brp_max;
    uint32_t brp_inc;
} bt_const_t;

typedef struct bt {
    uint32_t prop_seg;
    uint32_t phase_seg1;
    uint32_t phase_seg2;
    uint32_t sjw;
    uint32_t brp;
    uint32_t bitrate;      /* bit rate these values actually give */
    uint32_t sample_point; /* in tenths of a percent, e.g. 875 = 87.5 % */
} bt_t;

#define BT_DEFAULT_SAMPLE_POINT 875u

/*
 * Finds timing for `bitrate` with the sample point closest to
 * `sample_point` (tenths of a percent; 0 selects BT_DEFAULT_SAMPLE_POINT).
 * Only exact bit rates are accepted. Returns 0, or -1 if the controller
 * cannot produce that bit rate.
 */
int bt_calc(const bt_const_t *limits, uint32_t bitrate, uint32_t sample_point, bt_t *out);

/*
 * Checks explicit segment values against the limits and fills in the
 * derived bitrate and sample_point. Returns 0, or -1 if out of range.
 */
int bt_validate(const bt_const_t *limits, bt_t *bt);

#endif
