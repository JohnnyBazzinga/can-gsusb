/*
 * Copyright 2026 can-gsusb contributors
 * SPDX-License-Identifier: Apache-2.0
 */
#include "frame_ring.h"

#include <errno.h>
#include <stdlib.h>

int frame_ring_init(frame_ring_t *ring, unsigned capacity) {
    int rc;

    if (capacity == 0) return EINVAL;
    ring->slots = calloc(capacity, sizeof(*ring->slots));
    if (ring->slots == NULL) return ENOMEM;
    rc = pthread_mutex_init(&ring->lock, NULL);
    if (rc != 0) {
        free(ring->slots);
        ring->slots = NULL;
        return rc;
    }
    ring->capacity = capacity;
    ring->head = 0;
    ring->count = 0;
    ring->dropped = 0;
    return 0;
}

void frame_ring_destroy(frame_ring_t *ring) {
    if (ring->slots == NULL) return;
    pthread_mutex_destroy(&ring->lock);
    free(ring->slots);
    ring->slots = NULL;
}

int frame_ring_push(frame_ring_t *ring, const gcan_frame_t *frame) {
    int overwrote = 0;

    pthread_mutex_lock(&ring->lock);
    ring->slots[ring->head] = *frame;
    ring->head = (ring->head + 1) % ring->capacity;
    if (ring->count == ring->capacity) {
        /* head just advanced over the oldest frame */
        ring->dropped++;
        overwrote = 1;
    } else {
        ring->count++;
    }
    pthread_mutex_unlock(&ring->lock);
    return overwrote;
}

int frame_ring_pop(frame_ring_t *ring, gcan_frame_t *frame) {
    int got = 0;

    pthread_mutex_lock(&ring->lock);
    if (ring->count > 0) {
        unsigned tail = (ring->head + ring->capacity - ring->count) % ring->capacity;
        *frame = ring->slots[tail];
        ring->count--;
        got = 1;
    }
    pthread_mutex_unlock(&ring->lock);
    return got;
}

uint32_t frame_ring_take_dropped(frame_ring_t *ring) {
    uint32_t n;

    pthread_mutex_lock(&ring->lock);
    n = ring->dropped;
    ring->dropped = 0;
    pthread_mutex_unlock(&ring->lock);
    return n;
}
