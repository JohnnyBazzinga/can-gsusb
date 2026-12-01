/*
 * Copyright 2026 can-gsusb contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * Host-test stand-in for the QNX USB client library header: the part of the
 * interface the driver uses, implemented by fake_usbdi.c, which plays the
 * USB stack and the adapters. Written for the tests; not a QNX file.
 */
#ifndef FAKE_SYS_USBDI_H
#define FAKE_SYS_USBDI_H

#include <stddef.h>
#include <stdint.h>

#ifndef EOK
#define EOK 0
#endif

#define USBD_VERSION          0x0101
#define USBD_CONNECT_WAIT     60
#define USBD_CONNECT_WILDCARD 0xffffffffu
#define USBD_TIME_INFINITY    0xffffffffu

#define URB_DIR_IN        0x1u
#define URB_DIR_OUT       0x2u
#define URB_SHORT_XFER_OK 0x4u

#define USBD_URB_STATUS_MASK 0xff000000u
#define USBD_STATUS_CMP      0x01000000u
#define USBD_STATUS_CMP_ERR  0x02000000u
#define USBD_STATUS_TIMEOUT  0x04000000u
#define USBD_STATUS_ABORTED  0x08000000u
#define USBD_STATUS_STALL    0x00000004u

struct usbd_connection;
struct usbd_desc_node;
struct usbd_device;
struct usbd_pipe;
struct usbd_urb;

typedef struct usbd_device_descriptor {
    uint8_t  bLength;
    uint8_t  bDescriptorType;
    uint16_t idVendor;
    uint16_t idProduct;
    uint8_t  iManufacturer;
    uint8_t  iProduct;
    uint8_t  iSerialNumber;
} usbd_device_descriptor_t;

typedef struct usbd_string_descriptor {
    uint8_t  bLength;
    uint8_t  bDescriptorType;
    uint16_t bString[1];
} usbd_string_descriptor_t;

typedef struct usbd_interface_descriptor {
    uint8_t bLength;
    uint8_t bInterfaceNumber;
    uint8_t bInterfaceClass;
} usbd_interface_descriptor_t;

typedef struct usbd_endpoint_descriptor {
    uint8_t  bLength;
    uint8_t  bDescriptorType;
    uint8_t  bEndpointAddress;
    uint8_t  bmAttributes;
    uint16_t wMaxPacketSize;
} usbd_endpoint_descriptor_t;

typedef union usbd_descriptors {
    usbd_device_descriptor_t    device;
    usbd_interface_descriptor_t interface;
    usbd_endpoint_descriptor_t  endpoint;
    usbd_string_descriptor_t    string;
} usbd_descriptors_t;

typedef struct usbd_device_ident {
    uint32_t vendor;
    uint32_t device;
    uint32_t dclass;
    uint32_t subclass;
    uint32_t protocol;
} usbd_device_ident_t;

typedef struct usbd_device_instance {
    uint8_t             path;
    uint8_t             devno;
    uint16_t            generation;
    usbd_device_ident_t ident;
    uint32_t            config;
    uint32_t            iface;
    uint32_t            alternate;
} usbd_device_instance_t;

typedef struct usbd_funcs {
    uint32_t nentries;
    void (*insertion)(struct usbd_connection *, usbd_device_instance_t *instance);
    void (*removal)(struct usbd_connection *, usbd_device_instance_t *instance);
    void (*event)(struct usbd_connection *, usbd_device_instance_t *instance, uint16_t type);
} usbd_funcs_t;

#define _USBDI_NFUNCS ((sizeof(usbd_funcs_t) - sizeof(uint32_t)) / sizeof(void *))

typedef struct usbd_connect_parm {
    const char          *path;
    uint16_t             vusb;
    uint16_t             vusbd;
    uint32_t             flags;
    int32_t              argc;
    char               **argv;
    uint32_t             evtbufsz;
    usbd_device_ident_t *ident;
    usbd_funcs_t        *funcs;
    uint16_t             connect_wait;
    uint8_t              evtprio;
} usbd_connect_parm_t;

typedef void (*usbd_done_t)(struct usbd_urb *, struct usbd_pipe *, void *);

int usbd_connect(usbd_connect_parm_t *parm, struct usbd_connection **connection);
int usbd_disconnect(struct usbd_connection *connection);
int usbd_attach(struct usbd_connection *connection, usbd_device_instance_t *instance, size_t extra,
                struct usbd_device **device);
int usbd_detach(struct usbd_device *device);
int usbd_open_pipe(struct usbd_device *device, usbd_descriptors_t *desc, struct usbd_pipe **pipe);
int usbd_close_pipe(struct usbd_pipe *pipe);
int usbd_abort_pipe(struct usbd_pipe *pipe);

struct usbd_urb *usbd_alloc_urb(struct usbd_urb *link);
struct usbd_urb *usbd_free_urb(struct usbd_urb *urb);
void            *usbd_alloc(size_t size);
void             usbd_free(void *ptr);

int usbd_setup_vendor(struct usbd_urb *urb, uint32_t flags, uint16_t request, uint16_t rtype, uint16_t value,
                      uint16_t index, void *addr, uint32_t len);
int usbd_setup_bulk(struct usbd_urb *urb, uint32_t flags, void *addr, uint32_t len);
int usbd_io(struct usbd_urb *urb, struct usbd_pipe *pipe, usbd_done_t func, void *handle, uint32_t timeout);
int usbd_urb_status(struct usbd_urb *urb, uint32_t *status, uint32_t *length);

usbd_descriptors_t *usbd_parse_descriptors(struct usbd_device *device, struct usbd_desc_node *root, uint8_t type,
                                           int index, struct usbd_desc_node **node);
char               *usbd_string(struct usbd_device *device, uint8_t index, int langid);
usbd_device_descriptor_t    *usbd_device_descriptor(struct usbd_device *device, struct usbd_desc_node **node);
usbd_string_descriptor_t    *usbd_languages_descriptor(struct usbd_device *device, struct usbd_desc_node **node);
usbd_interface_descriptor_t *usbd_interface_descriptor(struct usbd_device *device, uint8_t config, uint8_t iface,
                                                       uint8_t alternate, struct usbd_desc_node **node);

#endif
