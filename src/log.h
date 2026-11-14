/*
 * Copyright 2026 can-gsusb contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * Logging to slog2 (read it with `slog2info -b can_gsusb`), optionally
 * mirrored to stderr when the driver runs in the foreground.
 */
#ifndef CAN_GSUSB_LOG_H
#define CAN_GSUSB_LOG_H

#include <sys/slog2.h>

/* verbosity: 0 = notices and above, 1 = info, 2 = debug. Returns 0 or errno. */
int  log_init(int verbosity, int to_stderr);
void log_write(int severity, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

#define LOGE(...) log_write(SLOG2_ERROR, __VA_ARGS__)
#define LOGW(...) log_write(SLOG2_WARNING, __VA_ARGS__)
#define LOGN(...) log_write(SLOG2_NOTICE, __VA_ARGS__)
#define LOGI(...) log_write(SLOG2_INFO, __VA_ARGS__)
#define LOGD(...) log_write(SLOG2_DEBUG1, __VA_ARGS__)

#endif
