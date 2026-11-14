/*
 * Copyright 2026 can-gsusb contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * Supervision by the QNX High Availability Manager (HAM).
 *
 * With -H the driver registers itself with a running `ham`:
 *   - if the process dies, HAM starts it again with the same command line;
 *   - the driver sends HAM a heartbeat only while its resource-manager
 *     thread is answering, so a driver that is alive but stuck is killed
 *     by HAM and then restarted like any other death.
 * A clean stop (SIGTERM) detaches first, so it is not treated as a failure.
 */
#ifndef CAN_GSUSB_HA_H
#define CAN_GSUSB_HA_H

typedef struct ha_probe {
    /* Asks the monitored thread to do one unit of work. Any thread. */
    void (*poke)(void *ctx);
    /* A counter that advances every time the monitored thread has run. */
    unsigned (*progress)(void *ctx);
    void *ctx;
} ha_probe_t;

/*
 * Registers with HAM and starts the heartbeat thread. `restart_cmd` is the
 * full command line HAM runs after a death. Returns EOK or an errno value;
 * on failure nothing is left registered.
 */
int ha_start(const char *entity, const char *restart_cmd, const ha_probe_t *probe);

/* Stops heartbeating and detaches from HAM. Safe to call if not started. */
void ha_stop(void);

#endif
