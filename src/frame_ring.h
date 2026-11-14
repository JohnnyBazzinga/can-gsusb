/*
 * Copyright 2026 can-gsusb contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * Bounded FIFO of CAN frames shared between a transport thread (producer)
 * and the libcan resource-manager thread (consumer).
 */
#ifndef CAN_GSUSB_FRAME_RING_H
#define CAN_GSUSB_FRAME_RING_H

#include <pthread.h>
#include <stdint.h>

#include "can_frame.h"

typedef struct frame_ring {
    pthread_mutex_t lock;
    gcan_frame_t   *slots;
    unsigned        capacity;
    unsigned        head; /* next slot to write */
    unsigned        count;
    uint32_t        dropped; /* frames discarded because the ring was full */
} frame_ring_t;

/* Returns 0, or an errno value. */
int  frame_ring_init(frame_ring_t *ring, unsigned capacity);
void frame_ring_destroy(frame_ring_t *ring);

/*
 * Adds a frame. When the ring is full the oldest frame is discarded, so the
 * consumer always sees the most recent traffic. Returns 1 if a frame was
 * discarded to make room, 0 otherwise.
 */
int frame_ring_push(frame_ring_t *ring, const gcan_frame_t *frame);

/* Removes the oldest frame. Returns 1 if a frame was copied out, 0 if empty. */
int frame_ring_pop(frame_ring_t *ring, gcan_frame_t *frame);

/* Returns the drop counter and resets it to zero. */
uint32_t frame_ring_take_dropped(frame_ring_t *ring);

#endif
