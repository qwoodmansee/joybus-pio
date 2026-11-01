#include "sagebox_gamepad.h"

#include <stdbool.h>
#include <string.h>

_Static_assert(sizeof(sagebox_gamepad_report_t) == SAGEBOX_GAMEPAD_REPORT_BYTES,
               "report size must match the HID report descriptor");

/** Bits of the two GameCube status bytes, read off the wire rather than a bitfield. */
enum {
    GC0_A = 1u << 0,
    GC0_B = 1u << 1,
    GC0_X = 1u << 2,
    GC0_Y = 1u << 3,
    GC0_START = 1u << 4,

    GC1_DPAD_LEFT = 1u << 0,
    GC1_DPAD_RIGHT = 1u << 1,
    GC1_DPAD_DOWN = 1u << 2,
    GC1_DPAD_UP = 1u << 3,
    GC1_Z = 1u << 4,
    GC1_R = 1u << 5,
    GC1_L = 1u << 6,
};

/** HID button slots. A, B, X, Y, Z and Start are the ones SDL's mapping names. */
enum {
    BUTTON_A = 1u << 0,
    BUTTON_B = 1u << 1,
    BUTTON_X = 1u << 2,
    BUTTON_Y = 1u << 3,
    BUTTON_L_CLICK = 1u << 4,
    BUTTON_R_CLICK = 1u << 5,
    BUTTON_Z = 1u << 6,
    BUTTON_START = 1u << 7,
};

static const uint8_t AXIS_CENTRE = 128;

/**
 * Widen a stick axis by 5/4 around centre, optionally flipped.
 *
 * A GameCube stick physically stops about 100 from centre and an axis runs to
 * 127, and Ship scales the axis to the N64's range. Left as it is, a pinned stick
 * reads about 79% and never quite reaches a full-speed run.
 */
static uint8_t widen_axis(uint8_t raw, bool flip) {
    int offset = ((int)raw - AXIS_CENTRE) * 5 / 4;
    if (flip) offset = -offset;
    if (offset > 127) offset = 127;
    if (offset < -128) offset = -128;
    return (uint8_t)(AXIS_CENTRE + offset);
}

/**
 * Analog trigger values at or below this are a released trigger.
 *
 * A GameCube trigger never rests at 0: the bench controller sits at 27-28. macOS
 * reduces a trigger to an on/off button with a low threshold, so that resting
 * value read as R and Z held down in Ship. 64 is 25%, the point Ship itself calls
 * a press, which leaves room for worn triggers that rest higher.
 */
static const uint8_t TRIGGER_REST_LIMIT = 64;

/** Zero at rest, then the live travel across the whole axis. A click is full travel. */
static uint8_t trigger_value(uint8_t analog, bool clicked) {
    if (clicked) return 255;
    if (analog <= TRIGGER_REST_LIMIT) return 0;
    return (uint8_t)(((int)analog - TRIGGER_REST_LIMIT) * 255 / (255 - TRIGGER_REST_LIMIT));
}

static uint8_t hat_from_dpad(uint8_t status) {
    const bool up = (status & GC1_DPAD_UP) != 0;
    const bool down = (status & GC1_DPAD_DOWN) != 0;
    const bool left = (status & GC1_DPAD_LEFT) != 0;
    const bool right = (status & GC1_DPAD_RIGHT) != 0;

    const bool vertical = up != down;
    const bool horizontal = left != right;

    if (vertical && horizontal) {
        if (up) return right ? 1 : 7;
        return right ? 3 : 5;
    }
    if (vertical) return up ? 0 : 4;
    if (horizontal) return right ? 2 : 6;
    return SAGEBOX_GAMEPAD_HAT_NONE;
}

void sagebox_gamepad_neutral(sagebox_gamepad_report_t *out) {
    memset(out, 0, sizeof(*out));
    out->left_x = AXIS_CENTRE;
    out->left_y = AXIS_CENTRE;
    out->right_x = AXIS_CENTRE;
    out->right_y = AXIS_CENTRE;
    out->hat = SAGEBOX_GAMEPAD_HAT_NONE;
}

void sagebox_gamepad_from_gc(const uint8_t *gc, sagebox_gamepad_report_t *out) {
    const uint8_t status0 = gc[0];
    const uint8_t status1 = gc[1];
    const bool l_click = (status1 & GC1_L) != 0;
    const bool r_click = (status1 & GC1_R) != 0;

    out->left_x = widen_axis(gc[2], false);
    out->left_y = widen_axis(gc[3], true);
    out->right_x = widen_axis(gc[4], false);
    out->right_y = widen_axis(gc[5], false);
    out->left_trigger = trigger_value(gc[6], l_click);
    out->right_trigger = trigger_value(gc[7], r_click);
    out->hat = hat_from_dpad(status1);

    uint8_t buttons = 0;
    if (status0 & GC0_A) buttons |= BUTTON_A;
    if (status0 & GC0_B) buttons |= BUTTON_B;
    if (status0 & GC0_X) buttons |= BUTTON_X;
    if (status0 & GC0_Y) buttons |= BUTTON_Y;
    if (status0 & GC0_START) buttons |= BUTTON_START;
    if (status1 & GC1_Z) buttons |= BUTTON_Z;
    if (l_click) buttons |= BUTTON_L_CLICK;
    if (r_click) buttons |= BUTTON_R_CLICK;
    out->buttons = buttons;
}
