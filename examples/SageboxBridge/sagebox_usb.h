// The Pico's USB identity: serial link + picotool reset + gamepad.

#ifndef SAGEBOX_USB_H
#define SAGEBOX_USB_H

#include <stdbool.h>

#include "sagebox_gamepad.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Queue one gamepad report. Returns false when the host cannot take it yet: no
 * host, not configured, or the last report still in flight. Never blocks, and
 * must be called from core 0, which owns the USB stack.
 */
bool sagebox_usb_send_gamepad(const sagebox_gamepad_report_t *report);

#ifdef __cplusplus
}
#endif

#endif
