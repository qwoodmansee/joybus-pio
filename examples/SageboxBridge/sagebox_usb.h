// The Pico's USB identity: serial link + picotool reset + one gamepad per port.

#ifndef SAGEBOX_USB_H
#define SAGEBOX_USB_H

#include <stdbool.h>
#include <stdint.h>

#include "sagebox_gamepad.h"

#ifdef __cplusplus
extern "C" {
#endif

/** One gamepad per wired front port. Matches CFG_TUD_HID in CMakeLists.txt. */
#define SAGEBOX_USB_GAMEPAD_COUNT 2u

/**
 * Queue one report on gamepad `pad`. Returns false when the host cannot take it
 * yet: no host, not configured, or that pad's last report still in flight. Never
 * blocks, and must be called from core 0, which owns the USB stack.
 */
bool sagebox_usb_send_gamepad(uint8_t pad, const sagebox_gamepad_report_t *report);

#ifdef __cplusplus
}
#endif

#endif
