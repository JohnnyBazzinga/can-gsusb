/*
 * Copyright 2026 can-gsusb contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * Host-test stand-in for the QNX header of the same name: only the names
 * the driver uses, with the values the USB specification gives them.
 */
#ifndef FAKE_SYS_USB100_H
#define FAKE_SYS_USB100_H

#define USB_VERSION 0x0100

#define USB_DESC_ENDPOINT 0x05
#define USB_ENDPOINT_IN   0x80u
#define USB_ATTRIB_BULK   0x02u

#define USB_RECIPIENT_INTERFACE 0x01u
#define USB_TYPE_VENDOR         0x40u

#endif
