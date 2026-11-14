/*
 * Copyright 2026 can-gsusb contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * CANopenNode target definitions for QNX 8.0, on top of the standard QNX
 * CAN client interface (sys/can_dcmd.h). The structure follows the
 * template in CANopenNode/example/CO_driver_target.h.
 */
#ifndef CO_DRIVER_TARGET_H
#define CO_DRIVER_TARGET_H

#include <pthread.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* --- Stack configuration -------------------------------------------------- */

/* The node can act as a CiA 309-3 gateway: NMT master and SDO client driven
 * by text commands. Whether it does is decided at run time (option -g). */
#define CO_CONFIG_NMT (CO_CONFIG_NMT_MASTER)
#define CO_CONFIG_SDO_CLI (CO_CONFIG_SDO_CLI_ENABLE | CO_CONFIG_SDO_CLI_SEGMENTED | CO_CONFIG_SDO_CLI_LOCAL)
#define CO_CONFIG_SDO_CLI_BUFFER_SIZE 1000
#define CO_CONFIG_FIFO (CO_CONFIG_FIFO_ENABLE | CO_CONFIG_FIFO_ASCII_COMMANDS | CO_CONFIG_FIFO_ASCII_DATATYPES)
#define CO_CONFIG_GTW                                                                                                 \
    (CO_CONFIG_GTW_ASCII | CO_CONFIG_GTW_ASCII_SDO | CO_CONFIG_GTW_ASCII_NMT | CO_CONFIG_GTW_ASCII_ERROR_DESC         \
     | CO_CONFIG_GTW_ASCII_PRINT_HELP)
#define CO_CONFIG_GTW_BLOCK_DL_LOOP  1
#define CO_CONFIG_GTWA_COMM_BUF_SIZE 2000
#define CO_CONFIG_GTWA_LOG_BUF_SIZE  2000
/* Nothing is kept across restarts in this demonstration. */
#define CO_CONFIG_STORAGE 0
#define CO_CONFIG_LSS 0

/* --- Basic types ---------------------------------------------------------- */

/* x86_64 and aarch64le are both little-endian. */
#define CO_LITTLE_ENDIAN
#define CO_SWAP_16(x) x
#define CO_SWAP_32(x) x
#define CO_SWAP_64(x) x

typedef uint_fast8_t bool_t;
typedef float        float32_t;
typedef double       float64_t;

/* Received CAN message as handed to the stack's receive callbacks. */
typedef struct {
    uint32_t ident; /* 11-bit identifier, bit 11 set for a remote frame */
    uint8_t  DLC;
    uint8_t  data[8];
} CO_CANrxMsg_t;

#define CO_CANrxMsg_readIdent(msg) ((uint16_t)(((const CO_CANrxMsg_t *)(msg))->ident & 0x07FFU))
#define CO_CANrxMsg_readDLC(msg)   ((uint8_t)(((const CO_CANrxMsg_t *)(msg))->DLC))
#define CO_CANrxMsg_readData(msg)  ((const uint8_t *)(((const CO_CANrxMsg_t *)(msg))->data))

typedef struct {
    uint16_t ident;
    uint16_t mask;
    void    *object;
    void (*CANrx_callback)(void *object, void *message);
} CO_CANrx_t;

typedef struct {
    uint32_t         ident; /* 11-bit identifier, bit 15 set for a remote frame */
    uint8_t          DLC;
    uint8_t          data[8];
    volatile bool_t  bufferFull;
    volatile bool_t  syncFlag;
} CO_CANtx_t;

typedef struct {
    void            *CANptr; /* co_qnx_can_t, the open CAN devices */
    CO_CANrx_t      *rxArray;
    uint16_t         rxSize;
    CO_CANtx_t      *txArray;
    uint16_t         txSize;
    uint16_t         CANerrorStatus;
    volatile bool_t  CANnormal;
    volatile bool_t  useCANrxFilters;
    volatile bool_t  bufferInhibitFlag;
    volatile bool_t  firstCANtxMessage;
    volatile uint16_t CANtxCount;
    uint32_t         errOld;
} CO_CANmodule_t;

typedef struct {
    void   *addr;
    size_t  len;
    uint8_t subIndexOD;
    uint8_t attr;
} CO_storage_entry_t;

/* --- Locking -------------------------------------------------------------- */

/*
 * Two threads use the stack: the main loop, and the receive thread that
 * calls the stack's receive callbacks. The callbacks only copy data and set
 * flags, as they would in an interrupt handler.
 */
extern pthread_mutex_t co_qnx_send_lock, co_qnx_emcy_lock, co_qnx_od_lock;

#define CO_LOCK_CAN_SEND(CAN_MODULE)   (void)pthread_mutex_lock(&co_qnx_send_lock)
#define CO_UNLOCK_CAN_SEND(CAN_MODULE) (void)pthread_mutex_unlock(&co_qnx_send_lock)
#define CO_LOCK_EMCY(CAN_MODULE)       (void)pthread_mutex_lock(&co_qnx_emcy_lock)
#define CO_UNLOCK_EMCY(CAN_MODULE)     (void)pthread_mutex_unlock(&co_qnx_emcy_lock)
#define CO_LOCK_OD(CAN_MODULE)         (void)pthread_mutex_lock(&co_qnx_od_lock)
#define CO_UNLOCK_OD(CAN_MODULE)       (void)pthread_mutex_unlock(&co_qnx_od_lock)

#define CO_MemoryBarrier() __sync_synchronize()
#define CO_FLAG_READ(rxNew) ((rxNew) != NULL)
#define CO_FLAG_SET(rxNew)                                                                                            \
    {                                                                                                                 \
        CO_MemoryBarrier();                                                                                           \
        rxNew = (void *)1L;                                                                                           \
    }
#define CO_FLAG_CLEAR(rxNew)                                                                                          \
    {                                                                                                                 \
        CO_MemoryBarrier();                                                                                           \
        rxNew = NULL;                                                                                                 \
    }

/* --- QNX side of the driver (CO_driver_qnx.c) ------------------------------ */

typedef struct co_qnx_can {
    int rx_fd; /* receive mailbox, e.g. /dev/can0/rx0 */
    int tx_fd; /* transmit mailbox, e.g. /dev/can0/tx1 */
} co_qnx_can_t;

/* Opens the raw mailboxes of a CAN unit. Returns 0, or an errno value. */
int co_qnx_can_open(co_qnx_can_t *can, const char *rx_path, const char *tx_path);

/* Starts the thread that reads frames and hands them to the stack. */
int co_qnx_rx_start(CO_CANmodule_t *CANmodule);

#ifdef __cplusplus
}
#endif

#endif /* CO_DRIVER_TARGET_H */
