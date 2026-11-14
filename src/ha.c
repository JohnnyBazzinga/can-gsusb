/*
 * Copyright 2026 can-gsusb contributors
 * SPDX-License-Identifier: Apache-2.0
 */
#include "ha.h"

#include <errno.h>
#include <ha/ham.h>
#include <pthread.h>
#include <signal.h>
#include <stdatomic.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "log.h"

/* HAM's shortest heartbeat period is one second. Two missed periods raise
 * a warning, four get the process killed. */
#define HA_PERIOD_NS    HAMHBEATMIN
#define HA_MISSED_LOW   2
#define HA_MISSED_HIGH  4
#define HA_TICK_MS      400 /* liveness is checked a little faster than the period */

static ham_entity_t *entity_handle;
static ha_probe_t    probe;
static pthread_t     thread;
static int           thread_started;
static atomic_int    stopping;

/*
 * Sends a heartbeat only if the monitored thread ran since the last tick,
 * then asks it to run again. A thread that stops answering therefore stops
 * the heartbeats, even though this thread is still fine.
 */
static void *heartbeat_main(void *arg) {
    const struct timespec tick = {.tv_sec = 0, .tv_nsec = HA_TICK_MS * 1000000L};
    unsigned              last;

    (void)arg;
    last = probe.progress(probe.ctx);
    probe.poke(probe.ctx);
    while (!atomic_load(&stopping)) {
        unsigned now;

        nanosleep(&tick, NULL);
        now = probe.progress(probe.ctx);
        if (now != last) ham_heartbeat();
        last = now;
        probe.poke(probe.ctx);
    }
    return NULL;
}

int ha_start(const char *entity, const char *restart_cmd, const ha_probe_t *p) {
    ham_condition_t *death, *stuck;
    int              rc;

    entity_handle = ham_attach_self(entity, HA_PERIOD_NS, HA_MISSED_LOW, HA_MISSED_HIGH, 0);
    if (entity_handle == NULL) {
        rc = errno;
        LOGE("cannot register with the High Availability Manager as '%s': %s%s", entity, strerror(rc),
             rc == EBADF || rc == ENOENT   ? " (is ham running?)"
             : rc == EPERM || rc == EACCES ? " (does the security policy let the driver connect to ham?)"
                                           : "");
        return rc;
    }

    /* Any death: start again with the same command line. */
    death = ham_condition(entity_handle, CONDDEATH, "death", HREARMAFTERRESTART);
    if (death == NULL || ham_action_restart(death, "restart", restart_cmd, HREARMAFTERRESTART) == NULL) {
        rc = errno;
        LOGE("cannot set the HAM restart action: %s", strerror(rc));
        goto fail;
    }
    /*
     * Heartbeats stopped although the process exists: kill it, which the
     * rule above turns into a restart. The action names this process id,
     * so it is not kept across restarts; the next instance adds its own.
     */
    stuck = ham_condition(entity_handle, CONDHBEATMISSEDHIGH, "stuck", 0);
    if (stuck == NULL || ham_action_notify_signal(stuck, "kill", 0, getpid(), SIGKILL, 0, 0, 0) == NULL) {
        rc = errno;
        LOGE("cannot set the HAM heartbeat action: %s", strerror(rc));
        goto fail;
    }

    probe = *p;
    atomic_store(&stopping, 0);
    rc = pthread_create(&thread, NULL, heartbeat_main, NULL);
    if (rc != 0) {
        LOGE("cannot start the heartbeat thread: %s", strerror(rc));
        goto fail;
    }
    thread_started = 1;
    LOGN("supervised by HAM as '%s'; restart command: %s", entity, restart_cmd);
    return EOK;

fail:
    ham_detach_self(entity_handle, 0);
    entity_handle = NULL;
    return rc;
}

void ha_stop(void) {
    if (thread_started) {
        atomic_store(&stopping, 1);
        pthread_join(thread, NULL);
        thread_started = 0;
    }
    if (entity_handle != NULL) {
        /* Detach before exiting, or HAM would restart a deliberate stop. */
        ham_detach_self(entity_handle, 0);
        entity_handle = NULL;
    }
}
