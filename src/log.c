/*
 * Copyright 2026 can-gsusb contributors
 * SPDX-License-Identifier: Apache-2.0
 */
#include "log.h"

#include <errno.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static slog2_buffer_t log_buffer;
static int            log_ready;
static int            log_stderr;
static int            log_level = SLOG2_NOTICE;

int log_init(int verbosity, int to_stderr) {
    slog2_buffer_set_config_t cfg;

    log_stderr = to_stderr;
    log_level = SLOG2_NOTICE + verbosity;
    if (log_level > SLOG2_DEBUG2) log_level = SLOG2_DEBUG2;

    memset(&cfg, 0, sizeof(cfg));
    cfg.num_buffers = 1;
    cfg.buffer_set_name = "can_gsusb";
    cfg.verbosity_level = (uint8_t)log_level;
    cfg.buffer_config[0].buffer_name = "can_gsusb";
    cfg.buffer_config[0].num_pages = 8;
    if (slog2_register(&cfg, &log_buffer, 0) == -1) return errno;
    log_ready = 1;
    return 0;
}

void log_write(int severity, const char *fmt, ...) {
    va_list ap;

    if (severity > log_level) return;
    if (log_ready) {
        va_start(ap, fmt);
        vslog2f(log_buffer, 0, (uint8_t)severity, fmt, ap);
        va_end(ap);
    }
    if (log_stderr || !log_ready) {
        va_start(ap, fmt);
        vfprintf(stderr, fmt, ap);
        va_end(ap);
        fputc('\n', stderr);
    }
}
