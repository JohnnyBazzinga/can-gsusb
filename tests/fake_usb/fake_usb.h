/*
 * Copyright 2026 can-gsusb contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * Controls of the simulated USB stack (fake_usbdi.c) for the host tests of
 * the gs_usb transport: plug adapters in and out, play the CAN bus they are
 * connected to, and look at what the driver told them.
 */
#ifndef FAKE_USB_H
#define FAKE_USB_H

#include <stdint.h>

enum { FAKE_GSUSB, FAKE_OTHER }; /* FAKE_OTHER: e.g. a mouse; answers no gs_usb request */

typedef struct fake_adapter_desc {
    int         kind;
    uint16_t    vid, pid;
    const char *manufacturer, *product, *serial;
    unsigned    channels;
    uint32_t    features;  /* feature bits reported and accepted as mode flags */
    uint32_t    fclk;
    int         dfu_first; /* report the firmware-update interface before the CAN one */
    int         stall_config; /* does not answer the device-configuration request */
} fake_adapter_desc_t;

/* What the driver has told one adapter so far. */
typedef struct fake_adapter_state {
    int      present, attached, started;
    uint32_t mode_flags;
    uint32_t bittiming[5]; /* prop_seg, phase_seg1, phase_seg2, sjw, brp */
    unsigned resets, starts, attaches;
    unsigned sent;         /* frames the driver put on the bus through it */
    unsigned held_echoes;
    unsigned in_pending;   /* receive URBs the driver has waiting */
} fake_adapter_state_t;

/* A candleLight-like adapter with these ids and serial number. */
fake_adapter_desc_t fake_candlelight(const char *serial);

void fake_usb_reset(void); /* forget every adapter; call with no connection open */
int  fake_usb_plug(const fake_adapter_desc_t *desc); /* returns the adapter's index */
void fake_usb_unplug(int adapter);
void fake_usb_settle(void); /* returns when the stack has delivered every callback */
/* A stack that, when an adapter is unplugged, never completes the URBs it held. */
void fake_usb_lose_cancelled(int lose);
/* ... or completes them only now, long after the fact. */
void fake_usb_return_lost(void);

void fake_adapter_get(int adapter, fake_adapter_state_t *state);
/* Copies the n-th frame the driver sent through the adapter (20 bytes on the wire). */
int  fake_bus_sent(int adapter, unsigned n, uint8_t wire[20]);
/* A frame arrives from the bus. `can_id` carries the flag bits as on the wire. */
void fake_bus_inject(int adapter, uint32_t can_id, uint8_t dlc, const uint8_t *data);
/* Arbitrary bytes on the bulk IN endpoint. */
void fake_bus_inject_raw(int adapter, const uint8_t *bytes, unsigned len);
/* While held, echoes of transmitted frames pile up in the adapter: a busy bus. */
void fake_adapter_hold_echoes(int adapter, int hold);

/* While held, the adapter does not take frames from the host: its buffer is full. */
void fake_adapter_hold_out(int adapter, int hold);
/*
 * While delayed, frames from the host go out on the bus (and are echoed) but
 * the completion of their URB is not reported until the delay is lifted: the
 * echo overtakes the completion.
 */
void fake_adapter_delay_out_completions(int adapter, int delay);
/* The next `count` frames from the host fail on the USB link. */
void fake_adapter_fail_out(int adapter, unsigned count);
/*
 * The next `count` control requests are not answered: they time out, with the
 * status the QNX 8.0 stack was seen to report (timeout and completed with
 * error together). Real adapters lose the first request in some situations.
 */
void fake_adapter_lose_requests(int adapter, unsigned count);
/* The next `count` attempts to attach find the adapter held by another program. */
void fake_adapter_busy(int adapter, unsigned count);

/* Mistakes in the use of the interface the stack noticed (double submit, ...). */
unsigned fake_usb_misuse(void);
/* Line of fake_usbdi.c that noticed the first one. */
unsigned fake_usb_misuse_line(void);
/* URBs and transfer buffers currently allocated. */
unsigned fake_usb_live_allocations(void);

#endif
