/*
 * Copyright 2026 can-gsusb contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * CANopenNode CAN driver for QNX 8.0. It talks to a QNX CAN driver through
 * the raw-frame devctls of sys/can_dcmd.h, so it works with any driver that
 * offers raw mailboxes. The function set and the buffer handling follow the
 * template in CANopenNode/example/CO_driver_blank.c.
 */
#include <devctl.h>
#include <errno.h>
#include <fcntl.h>
#include <string.h>
#include <sys/can_dcmd.h>
#include <unistd.h>

#include "301/CO_driver.h"

/* A QNX MID holds an 11-bit identifier in bits 18..28. */
#define MID_SID_SHIFT 18u

#define RX_RTR_FLAG 0x0800U /* in CO_CANrx_t.ident and CO_CANrxMsg_t.ident */
#define TX_RTR_FLAG 0x8000U /* in CO_CANtx_t.ident */

pthread_mutex_t co_qnx_send_lock = PTHREAD_MUTEX_INITIALIZER;
pthread_mutex_t co_qnx_emcy_lock = PTHREAD_MUTEX_INITIALIZER;
pthread_mutex_t co_qnx_od_lock = PTHREAD_MUTEX_INITIALIZER;

/* Keeps the receive thread away from the filter table while it is rebuilt. */
static pthread_mutex_t rx_lock = PTHREAD_MUTEX_INITIALIZER;
static uint16_t        tx_failures;

int co_qnx_can_open(co_qnx_can_t *can, const char *rx_path, const char *tx_path) {
    can->rx_fd = open(rx_path, O_RDWR);
    if (can->rx_fd == -1) return errno;
    can->tx_fd = open(tx_path, O_RDWR);
    if (can->tx_fd == -1) {
        int rc = errno;
        close(can->rx_fd);
        return rc;
    }
    return 0;
}

/* --- receive -------------------------------------------------------------- */

static void *rx_main(void *arg) {
    CO_CANmodule_t *CANmodule = arg;
    co_qnx_can_t   *can = CANmodule->CANptr;

    for (;;) {
        struct can_msg msg;
        CO_CANrxMsg_t  rcv;
        CO_CANrx_t    *buffer;
        int            rc;

        memset(&msg, 0, sizeof(msg));
        rc = devctl(can->rx_fd, CAN_DEVCTL_RX_FRAME_RAW_BLOCK, &msg, sizeof(msg), NULL);
        if (rc == EINTR) continue;
        if (rc != EOK) {
            /* The CAN driver went away (it may be restarted by HAM). */
            CANmodule->CANerrorStatus |= CO_CAN_ERRRX_OVERFLOW;
            usleep(100000);
            continue;
        }
        /* CANopen uses 11-bit identifiers only. */
        if (msg.ext.is_extended_mid) continue;

        rcv.ident = (msg.mid >> MID_SID_SHIFT) & 0x07FFU;
        if (msg.ext.is_remote_frame) rcv.ident |= RX_RTR_FLAG;
        rcv.DLC = msg.len > 8 ? 8 : (uint8_t)msg.len;
        memcpy(rcv.data, msg.dat, rcv.DLC);

        pthread_mutex_lock(&rx_lock);
        if (CANmodule->CANnormal) {
            buffer = CANmodule->rxArray;
            for (uint16_t i = CANmodule->rxSize; i > 0U; i--, buffer++) {
                if (((rcv.ident ^ buffer->ident) & buffer->mask) == 0U) {
                    if (buffer->CANrx_callback != NULL) buffer->CANrx_callback(buffer->object, &rcv);
                    break;
                }
            }
        }
        pthread_mutex_unlock(&rx_lock);
    }
    return NULL;
}

int co_qnx_rx_start(CO_CANmodule_t *CANmodule) {
    pthread_t thread;

    return pthread_create(&thread, NULL, rx_main, CANmodule);
}

/* --- functions the stack calls ---------------------------------------------- */

void CO_CANsetConfigurationMode(void *CANptr) { (void)CANptr; }

void CO_CANsetNormalMode(CO_CANmodule_t *CANmodule) { CANmodule->CANnormal = true; }

CO_ReturnError_t CO_CANmodule_init(CO_CANmodule_t *CANmodule, void *CANptr, CO_CANrx_t rxArray[], uint16_t rxSize,
                                   CO_CANtx_t txArray[], uint16_t txSize, uint16_t CANbitRate) {
    (void)CANbitRate; /* the bit rate belongs to the CAN driver (can-gsusb -b) */

    if (CANmodule == NULL || CANptr == NULL || rxArray == NULL || txArray == NULL) return CO_ERROR_ILLEGAL_ARGUMENT;

    pthread_mutex_lock(&rx_lock);
    CANmodule->CANptr = CANptr;
    CANmodule->rxArray = rxArray;
    CANmodule->rxSize = rxSize;
    CANmodule->txArray = txArray;
    CANmodule->txSize = txSize;
    CANmodule->CANerrorStatus = 0;
    CANmodule->CANnormal = false;
    CANmodule->useCANrxFilters = false; /* frames are matched in rx_main() */
    CANmodule->bufferInhibitFlag = false;
    CANmodule->firstCANtxMessage = true;
    CANmodule->CANtxCount = 0U;
    CANmodule->errOld = 0U;
    for (uint16_t i = 0U; i < rxSize; i++) {
        rxArray[i].ident = 0U;
        rxArray[i].mask = 0xFFFFU;
        rxArray[i].object = NULL;
        rxArray[i].CANrx_callback = NULL;
    }
    for (uint16_t i = 0U; i < txSize; i++) txArray[i].bufferFull = false;
    pthread_mutex_unlock(&rx_lock);
    return CO_ERROR_NO;
}

void CO_CANmodule_disable(CO_CANmodule_t *CANmodule) {
    if (CANmodule != NULL) CANmodule->CANnormal = false;
}

CO_ReturnError_t CO_CANrxBufferInit(CO_CANmodule_t *CANmodule, uint16_t index, uint16_t ident, uint16_t mask,
                                    bool_t rtr, void *object, void (*CANrx_callback)(void *object, void *message)) {
    CO_CANrx_t *buffer;

    if (CANmodule == NULL || object == NULL || CANrx_callback == NULL || index >= CANmodule->rxSize) {
        return CO_ERROR_ILLEGAL_ARGUMENT;
    }
    pthread_mutex_lock(&rx_lock);
    buffer = &CANmodule->rxArray[index];
    buffer->object = object;
    buffer->CANrx_callback = CANrx_callback;
    buffer->ident = (ident & 0x07FFU) | (rtr ? RX_RTR_FLAG : 0U);
    buffer->mask = (mask & 0x07FFU) | RX_RTR_FLAG;
    pthread_mutex_unlock(&rx_lock);
    return CO_ERROR_NO;
}

CO_CANtx_t *CO_CANtxBufferInit(CO_CANmodule_t *CANmodule, uint16_t index, uint16_t ident, bool_t rtr,
                               uint8_t noOfBytes, bool_t syncFlag) {
    CO_CANtx_t *buffer;

    if (CANmodule == NULL || index >= CANmodule->txSize) return NULL;
    buffer = &CANmodule->txArray[index];
    buffer->ident = ((uint32_t)ident & 0x07FFU) | (rtr ? TX_RTR_FLAG : 0U);
    buffer->DLC = noOfBytes > 8U ? 8U : noOfBytes;
    buffer->bufferFull = false;
    buffer->syncFlag = syncFlag;
    return buffer;
}

/* Hands one frame to the CAN driver. Returns EOK or an errno value. */
static int transmit(CO_CANmodule_t *CANmodule, const CO_CANtx_t *buffer) {
    co_qnx_can_t  *can = CANmodule->CANptr;
    struct can_msg msg;

    memset(&msg, 0, sizeof(msg));
    msg.mid = (buffer->ident & 0x07FFU) << MID_SID_SHIFT;
    msg.ext.is_remote_frame = (buffer->ident & TX_RTR_FLAG) != 0U;
    msg.len = buffer->DLC;
    memcpy(msg.dat, buffer->data, buffer->DLC);
    return devctl(can->tx_fd, CAN_DEVCTL_TX_FRAME_RAW, &msg, sizeof(msg), NULL);
}

CO_ReturnError_t CO_CANsend(CO_CANmodule_t *CANmodule, CO_CANtx_t *buffer) {
    CO_ReturnError_t err = CO_ERROR_NO;

    if (buffer->bufferFull) {
        /* The previous frame of this object is still waiting. */
        if (!CANmodule->firstCANtxMessage) CANmodule->CANerrorStatus |= CO_CAN_ERRTX_OVERFLOW;
        err = CO_ERROR_TX_OVERFLOW;
    }

    CO_LOCK_CAN_SEND(CANmodule);
    if (CANmodule->CANtxCount == 0U && transmit(CANmodule, buffer) == EOK) {
        CANmodule->bufferInhibitFlag = buffer->syncFlag;
        CANmodule->firstCANtxMessage = false;
    } else if (!buffer->bufferFull) {
        /* Keep it; CO_CANmodule_process() tries again. */
        buffer->bufferFull = true;
        CANmodule->CANtxCount++;
    }
    CO_UNLOCK_CAN_SEND(CANmodule);
    return err;
}

void CO_CANclearPendingSyncPDOs(CO_CANmodule_t *CANmodule) {
    uint32_t tpdoDeleted = 0U;

    CO_LOCK_CAN_SEND(CANmodule);
    if (CANmodule->bufferInhibitFlag) {
        CANmodule->bufferInhibitFlag = false;
        tpdoDeleted = 1U;
    }
    if (CANmodule->CANtxCount != 0U) {
        CO_CANtx_t *buffer = &CANmodule->txArray[0];

        for (uint16_t i = CANmodule->txSize; i > 0U; i--, buffer++) {
            if (buffer->bufferFull && buffer->syncFlag) {
                buffer->bufferFull = false;
                CANmodule->CANtxCount--;
                tpdoDeleted = 2U;
            }
        }
    }
    CO_UNLOCK_CAN_SEND(CANmodule);
    if (tpdoDeleted != 0U) CANmodule->CANerrorStatus |= CO_CAN_ERRTX_PDO_LATE;
}

/* Called from the main loop: sends the frames CO_CANsend() had to keep. */
void CO_CANmodule_process(CO_CANmodule_t *CANmodule) {
    CO_LOCK_CAN_SEND(CANmodule);
    if (CANmodule->CANtxCount != 0U) {
        CO_CANtx_t *buffer = &CANmodule->txArray[0];

        for (uint16_t i = CANmodule->txSize; i > 0U && CANmodule->CANtxCount != 0U; i--, buffer++) {
            if (!buffer->bufferFull) continue;
            if (transmit(CANmodule, buffer) != EOK) {
                if (tx_failures < UINT16_MAX) tx_failures++;
                break; /* the driver cannot take it yet; later frames wait too */
            }
            buffer->bufferFull = false;
            CANmodule->CANtxCount--;
            CANmodule->bufferInhibitFlag = buffer->syncFlag;
            CANmodule->firstCANtxMessage = false;
            tx_failures = 0;
        }
    }
    /* A second of failed attempts in a row is reported as a passive bus. */
    if (tx_failures >= 1000U) {
        CANmodule->CANerrorStatus |= CO_CAN_ERRTX_PASSIVE;
    } else {
        CANmodule->CANerrorStatus &= (uint16_t)~(CO_CAN_ERRTX_PASSIVE | CO_CAN_ERRTX_OVERFLOW);
    }
    CO_UNLOCK_CAN_SEND(CANmodule);
}
