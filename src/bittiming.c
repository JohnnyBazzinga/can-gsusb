/*
 * Copyright 2026 can-gsusb contributors
 * SPDX-License-Identifier: Apache-2.0
 */
#include "bittiming.h"

static uint32_t udiff(uint32_t a, uint32_t b) { return a > b ? a - b : b - a; }

static uint32_t umin(uint32_t a, uint32_t b) { return a < b ? a : b; }

static int limits_ok(const bt_const_t *l) {
    return l->fclk != 0 && l->brp_min != 0 && l->brp_inc != 0 && l->brp_min <= l->brp_max &&
           l->tseg1_min != 0 && l->tseg1_min <= l->tseg1_max && l->tseg2_min != 0 &&
           l->tseg2_min <= l->tseg2_max && l->sjw_max != 0;
}

int bt_calc(const bt_const_t *limits, uint32_t bitrate, uint32_t sample_point, bt_t *out) {
    uint32_t best_err = UINT32_MAX;
    uint32_t best_tq = 0;
    int found = 0;

    if (!limits_ok(limits) || bitrate == 0) return -1;
    if (sample_point == 0) sample_point = BT_DEFAULT_SAMPLE_POINT;
    if (sample_point >= 1000) return -1;

    for (uint32_t brp = limits->brp_min; brp <= limits->brp_max; brp += limits->brp_inc) {
        uint64_t div = (uint64_t)brp * bitrate;
        uint32_t tq; /* time quanta per bit, including the sync segment */

        if (div > limits->fclk) break; /* fewer than one quantum per bit from here on */
        if (limits->fclk % div != 0) continue;
        tq = (uint32_t)(limits->fclk / div);
        if (tq < 1 + limits->tseg1_min + limits->tseg2_min) break; /* tq only shrinks */
        if (tq > 1 + limits->tseg1_max + limits->tseg2_max) continue;

        /* Try the two tseg2 values around the requested sample point. */
        uint32_t ideal = (tq * (1000 - sample_point) + 500) / 1000;
        for (int delta = -1; delta <= 1; delta++) {
            uint32_t tseg2, tseg1, sp, err;

            if (delta < 0 && ideal == 0) continue;
            tseg2 = ideal + (uint32_t)delta;
            if (tseg2 < limits->tseg2_min || tseg2 > limits->tseg2_max) continue;
            if (tseg2 + 1 >= tq) continue;
            tseg1 = tq - 1 - tseg2;
            if (tseg1 < limits->tseg1_min || tseg1 > limits->tseg1_max) continue;

            sp = (1000 * (1 + tseg1)) / tq;
            err = udiff(sp, sample_point);
            /* Prefer the closest sample point, then the finer resolution. */
            if (err < best_err || (err == best_err && tq > best_tq)) {
                best_err = err;
                best_tq = tq;
                out->brp = brp;
                out->phase_seg2 = tseg2;
                out->prop_seg = tseg1 / 2;
                out->phase_seg1 = tseg1 - out->prop_seg;
                if (out->prop_seg == 0) { /* tseg1 == 1 */
                    out->prop_seg = 1;
                    out->phase_seg1 = 0;
                }
                out->sample_point = sp;
                out->bitrate = bitrate;
                found = 1;
            }
        }
    }
    if (!found) return -1;

    out->sjw = umin(limits->sjw_max, umin(out->phase_seg1, out->phase_seg2 / 2));
    if (out->sjw == 0) out->sjw = 1;
    return 0;
}

int bt_validate(const bt_const_t *limits, bt_t *bt) {
    uint32_t tseg1 = bt->prop_seg + bt->phase_seg1;
    uint32_t tq = 1 + tseg1 + bt->phase_seg2;

    if (!limits_ok(limits)) return -1;
    if (bt->brp < limits->brp_min || bt->brp > limits->brp_max) return -1;
    if ((bt->brp - limits->brp_min) % limits->brp_inc != 0) return -1;
    if (tseg1 < limits->tseg1_min || tseg1 > limits->tseg1_max) return -1;
    if (bt->phase_seg2 < limits->tseg2_min || bt->phase_seg2 > limits->tseg2_max) return -1;
    if (bt->sjw == 0 || bt->sjw > limits->sjw_max || bt->sjw > bt->phase_seg2) return -1;

    bt->bitrate = (uint32_t)(limits->fclk / ((uint64_t)bt->brp * tq));
    bt->sample_point = (1000 * (1 + tseg1)) / tq;
    return 0;
}
