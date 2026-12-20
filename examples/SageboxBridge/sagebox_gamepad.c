#include "sagebox_gamepad.h"

#include <stdbool.h>
#include <string.h>

#include "sagebox_routing.h"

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
 * A GameCube trigger never rests at 0: the bench controller sits at 26-28. A host
 * that reduces a trigger to an on/off button reads that as held: macOS's
 * GameController framework did, showing R and Z stuck down in Ship. As low as
 * resting triggers allow, because everything under it is analog travel thrown away.
 */
static const uint8_t TRIGGER_REST_LIMIT = 40;

/** Zero at rest, then the live travel across the whole axis. A click is full travel. */
static uint8_t trigger_value(uint8_t analog, bool clicked) {
    if (clicked) return 255;
    if (analog <= TRIGGER_REST_LIMIT) return 0;
    return (uint8_t)(((int)analog - TRIGGER_REST_LIMIT) * 255 / (255 - TRIGGER_REST_LIMIT));
}

static uint8_t hat_from_dpad(bool up, bool down, bool left, bool right) {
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
    out->hat = hat_from_dpad((status1 & GC1_DPAD_UP) != 0, (status1 & GC1_DPAD_DOWN) != 0,
                             (status1 & GC1_DPAD_LEFT) != 0, (status1 & GC1_DPAD_RIGHT) != 0);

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

/** Stretch an N64 stick's usual travel across the axis, optionally flipped. */
static uint8_t widen_n64_axis(uint8_t raw, bool flip) {
    int offset = (int)(int8_t)raw * 127 / SAGEBOX_N64_STICK_RANGE;
    if (flip) offset = -offset;
    if (offset > 127) offset = 127;
    if (offset < -128) offset = -128;
    return (uint8_t)(AXIS_CENTRE + offset);
}

/** A pair of C buttons as one axis. Both held cancels, as on the D-pad. */
static uint8_t axis_from_c_buttons(bool high, bool low) {
    if (high == low) return AXIS_CENTRE;
    return high ? 255 : 0;
}

void sagebox_gamepad_from_n64(const uint8_t *n64, sagebox_gamepad_report_t *out) {
    const uint8_t b0 = n64[SAGEBOX_N64_BYTE_BUTTONS0];
    const uint8_t b1 = n64[SAGEBOX_N64_BYTE_BUTTONS1];

    out->left_x = widen_n64_axis(n64[SAGEBOX_N64_BYTE_STICK_X], false);
    out->left_y = widen_n64_axis(n64[SAGEBOX_N64_BYTE_STICK_Y], true);
    out->right_x =
        axis_from_c_buttons((b1 & SAGEBOX_N64_C_RIGHT) != 0, (b1 & SAGEBOX_N64_C_LEFT) != 0);
    // Up is high on this axis, the same as the GameCube C-stick.
    out->right_y = axis_from_c_buttons((b1 & SAGEBOX_N64_C_UP) != 0, (b1 & SAGEBOX_N64_C_DOWN) != 0);

    // Not the GameCube's Z slot. Ship's default Z is the left trigger, and the
    // GameCube Z slot is a shoulder Ship leaves unbound, which is fine for a
    // GameCube pad and would leave an N64 pad with no Z-targeting at all.
    out->left_trigger = (b0 & SAGEBOX_N64_Z) ? 255 : 0;
    out->right_trigger = (b1 & SAGEBOX_N64_R) ? 255 : 0;

    out->hat = hat_from_dpad((b0 & SAGEBOX_N64_DPAD_UP) != 0, (b0 & SAGEBOX_N64_DPAD_DOWN) != 0,
                             (b0 & SAGEBOX_N64_DPAD_LEFT) != 0,
                             (b0 & SAGEBOX_N64_DPAD_RIGHT) != 0);

    uint8_t buttons = 0;
    if (b0 & SAGEBOX_N64_A) buttons |= BUTTON_A;
    if (b0 & SAGEBOX_N64_B) buttons |= BUTTON_B;
    if (b0 & SAGEBOX_N64_START) buttons |= BUTTON_START;
    if (b1 & SAGEBOX_N64_L) buttons |= BUTTON_Z;  // The free shoulder, so L stays bindable.
    out->buttons = buttons;
}
