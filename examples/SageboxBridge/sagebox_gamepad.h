// The USB gamepad report: what a host sees when the Sagebox is plugged into a
// computer instead of the Pi.
//
// The report layout is NOT a free choice. Ship of Harkinian only lists a device
// when SDL_IsGameController() says yes, and that needs a mapping string keyed on
// the USB ids. So this layout and the ids in sagebox_usb.c together reproduce one
// mapping that already ships inside SDL, for macOS:
//
//   03000000260900008888000088020000,Cyber Gadget GameCube Controller,
//     a:b0,b:b1,x:b2,y:b3,rightshoulder:b6,start:b7,
//     dpup:h0.1,dpright:h0.2,dpdown:h0.4,dpleft:h0.8,
//     leftx:a0,lefty:a1,rightx:a2,righty:a3~,lefttrigger:a4,righttrigger:a5
//
// SDL's macOS driver numbers axes by HID usage (X, Y, Z, Rx, Ry, Rz = a0..a5) and
// buttons by button number. That is Port 1's route, and why its triggers are
// analog. Port 2 goes through Apple's GameController framework, whose inputs have
// the same shape but whose triggers are on/off, which suits an N64 pad. The HID
// usages in sagebox_usb.c decide which pad goes which way.
//
// A wrong slot is not an error anywhere: it just plays as "up is down". That is
// what test/gamepad_test.c pins.
//
// No pico-sdk dependency, so it is checked on the host with the framing and
// routing code.

#ifndef SAGEBOX_GAMEPAD_H
#define SAGEBOX_GAMEPAD_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SAGEBOX_GAMEPAD_REPORT_BYTES 8u

/** No direction held. Also what the HID descriptor declares as the null state. */
#define SAGEBOX_GAMEPAD_HAT_NONE 8u

/** Field order is the wire order, and must match the HID report descriptor. */
typedef struct __attribute__((packed)) {
    uint8_t left_x;        /**< HID X,  SDL a0. */
    uint8_t left_y;        /**< HID Y,  SDL a1. Up is LOW. */
    uint8_t right_x;       /**< HID Z,  SDL a2. */
    uint8_t right_y;       /**< HID Rx, SDL a3. Up is HIGH: SDL's mapping inverts it. */
    uint8_t left_trigger;  /**< HID Ry, SDL a4. */
    uint8_t right_trigger; /**< HID Rz, SDL a5. */
    uint8_t hat;           /**< 0 = up, clockwise to 7; SAGEBOX_GAMEPAD_HAT_NONE when idle. */
    uint8_t buttons;       /**< Bit n = HID button n+1 = SDL b(n). */
} sagebox_gamepad_report_t;

/** Sticks centred, nothing held. Sent whenever no controller is answering. */
void sagebox_gamepad_neutral(sagebox_gamepad_report_t *out);

/** Convert one raw 8-byte GameCube poll reply. `gc` must point at all 8 bytes. */
void sagebox_gamepad_from_gc(const uint8_t *gc, sagebox_gamepad_report_t *out);

/** Convert one raw 4-byte N64 poll reply. `n64` must point at all 4 bytes. */
void sagebox_gamepad_from_n64(const uint8_t *n64, sagebox_gamepad_report_t *out);

#ifdef __cplusplus
}
#endif

#endif
