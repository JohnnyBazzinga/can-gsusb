/*
 * Copyright 2026 can-gsusb contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * Test helper for the QNX target: holds or continues one thread of another
 * process. test_ham.sh uses it to block the driver's resource-manager
 * thread while the rest of the process keeps running.
 */
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/neutrino.h>

int main(int argc, char *argv[]) {
    pid_t pid;
    int   tid, cmd;

    if (argc != 4 || (strcmp(argv[3], "hold") != 0 && strcmp(argv[3], "cont") != 0)) {
        fprintf(stderr, "usage: holdthread pid tid hold|cont\n");
        return EXIT_FAILURE;
    }
    pid = (pid_t)atoi(argv[1]);
    tid = atoi(argv[2]);
    cmd = strcmp(argv[3], "hold") == 0 ? _NTO_TCTL_ONE_THREAD_HOLD : _NTO_TCTL_ONE_THREAD_CONT;
    if (ThreadCtlExt(pid, tid, cmd, (void *)(intptr_t)tid) == -1) {
        fprintf(stderr, "holdthread: %s\n", strerror(errno));
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
