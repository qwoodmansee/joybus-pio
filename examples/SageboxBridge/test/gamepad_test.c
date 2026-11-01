// Host test for the GameCube -> USB gamepad report.
//
// Every axis and button here reaches the game through a mapping string we do
// not own (see sagebox_gamepad.h), so a wrong slot does not fail anywhere: it
// plays as "up is down" or "C-left is Z". These vectors pin the slot each input
// lands in.
//
// Build and run:  ./test/run-host-tests.sh

#include "../sagebox_gamepad.h"

#include <stdio.h>
#include <string.h>

static int failures = 0;
static int checks = 0;

#define CHECK(cond, ...)                                       \
    do {                                                       \
        checks++;                                              \
        if (!(cond)) {                                         \
            failures++;                                        \
            printf("  FAIL %s:%d  ", __FILE__, __LINE__);      \
            printf(__VA_ARGS__);                               \
            printf("\n");                                      \
        }                                                      \
    } while (0)

// Byte 0: 0 0 0 Start Y X B A.  Byte 1: 1 L R Z Up Down Right Left.
#define B0_A 0x01u
#define B0_B 0x02u
#define B0_X 0x04u
#define B0_Y 0x08u
#define B0_START 0x10u
#define B1_DL 0x01u
#define B1_DR 0x02u
#define B1_DD 0x04u
#define B1_DU 0x08u
#define B1_Z 0x10u
#define B1_R 0x20u
#define B1_L 0x40u
#define B1_ALWAYS 0x80u

/** A resting controller: nothing held, both sticks centred, triggers released. */
static void rest(uint8_t gc[8]) {
    const uint8_t idle[8] = {0x00, B1_ALWAYS, 128, 128, 128, 128, 0, 0};
    memcpy(gc, idle, 8);
}

static sagebox_gamepad_report_t convert(const uint8_t gc[8]) {
    sagebox_gamepad_report_t out;
    memset(&out, 0xEE, sizeof(out));
    sagebox_gamepad_from_gc(gc, &out);
    return out;
}

static void test_report_is_exactly_the_bytes_the_descriptor_declares(void) {
    CHECK(sizeof(sagebox_gamepad_report_t) == SAGEBOX_GAMEPAD_REPORT_BYTES, "size %zu",
          sizeof(sagebox_gamepad_report_t));
    CHECK(SAGEBOX_GAMEPAD_REPORT_BYTES == 8, "bytes %u", SAGEBOX_GAMEPAD_REPORT_BYTES);
}

static void test_neutral_is_centred_with_nothing_held(void) {
    sagebox_gamepad_report_t out;
    memset(&out, 0xEE, sizeof(out));
    sagebox_gamepad_neutral(&out);

    CHECK(out.left_x == 128, "left_x %u", out.left_x);
    CHECK(out.left_y == 128, "left_y %u", out.left_y);
    CHECK(out.right_x == 128, "right_x %u", out.right_x);
    CHECK(out.right_y == 128, "right_y %u", out.right_y);
    CHECK(out.left_trigger == 0, "lt %u", out.left_trigger);
    CHECK(out.right_trigger == 0, "rt %u", out.right_trigger);
    CHECK(out.hat == SAGEBOX_GAMEPAD_HAT_NONE, "hat %u", out.hat);
    CHECK(out.buttons == 0, "buttons 0x%02x", out.buttons);
}

static void test_a_resting_controller_equals_neutral(void) {
    uint8_t gc[8];
    rest(gc);
    const sagebox_gamepad_report_t out = convert(gc);

    sagebox_gamepad_report_t neutral;
    sagebox_gamepad_neutral(&neutral);
    CHECK(memcmp(&out, &neutral, sizeof(out)) == 0, "resting controller is not neutral");
}

/** The slot numbers are the ones in SDL's Cyber Gadget mapping string. */
static void test_each_button_lands_in_the_slot_sdl_reads_it_from(void) {
    uint8_t gc[8];

    rest(gc);
    gc[0] |= B0_A;
    CHECK(convert(gc).buttons == (1u << 0), "A 0x%02x", convert(gc).buttons);

    rest(gc);
    gc[0] |= B0_B;
    CHECK(convert(gc).buttons == (1u << 1), "B 0x%02x", convert(gc).buttons);

    rest(gc);
    gc[0] |= B0_X;
    CHECK(convert(gc).buttons == (1u << 2), "X 0x%02x", convert(gc).buttons);

    rest(gc);
    gc[0] |= B0_Y;
    CHECK(convert(gc).buttons == (1u << 3), "Y 0x%02x", convert(gc).buttons);

    rest(gc);
    gc[1] |= B1_Z;
    CHECK(convert(gc).buttons == (1u << 6), "Z 0x%02x", convert(gc).buttons);

    rest(gc);
    gc[0] |= B0_START;
    CHECK(convert(gc).buttons == (1u << 7), "Start 0x%02x", convert(gc).buttons);
}

static void test_the_always_set_wire_bit_presses_nothing(void) {
    uint8_t gc[8];
    rest(gc);
    CHECK(gc[1] == B1_ALWAYS, "fixture");
    CHECK(convert(gc).buttons == 0, "buttons 0x%02x", convert(gc).buttons);
    CHECK(convert(gc).hat == SAGEBOX_GAMEPAD_HAT_NONE, "hat %u", convert(gc).hat);
}

static void test_dpad_becomes_a_hat(void) {
    static const struct {
        uint8_t bits;
        uint8_t hat;
    } CASES[] = {
        {B1_DU, 0},
        {B1_DU | B1_DR, 1},
        {B1_DR, 2},
        {B1_DD | B1_DR, 3},
        {B1_DD, 4},
        {B1_DD | B1_DL, 5},
        {B1_DL, 6},
        {B1_DU | B1_DL, 7},
        // Impossible on the cross, reachable on a worn or a third-party pad.
        {B1_DU | B1_DD, SAGEBOX_GAMEPAD_HAT_NONE},
        {B1_DL | B1_DR, SAGEBOX_GAMEPAD_HAT_NONE},
    };
    for (size_t i = 0; i < sizeof(CASES) / sizeof(CASES[0]); i++) {
        uint8_t gc[8];
        rest(gc);
        gc[1] |= CASES[i].bits;
        const uint8_t hat = convert(gc).hat;
        CHECK(hat == CASES[i].hat, "bits 0x%02x hat %u want %u", CASES[i].bits, hat,
              CASES[i].hat);
    }
}

/** SDL's left Y has no `~`, so HID up (low) must be GameCube up (high). */
static void test_left_stick_up_is_low_and_right_is_high(void) {
    uint8_t gc[8];
    rest(gc);
    gc[2] = 208;  // right
    gc[3] = 208;  // up
    const sagebox_gamepad_report_t out = convert(gc);
    CHECK(out.left_x > 128, "left_x %u", out.left_x);
    CHECK(out.left_y < 128, "left_y %u", out.left_y);

    rest(gc);
    gc[2] = 48;  // left
    gc[3] = 48;  // down
    const sagebox_gamepad_report_t opposite = convert(gc);
    CHECK(opposite.left_x < 128, "left_x %u", opposite.left_x);
    CHECK(opposite.left_y > 128, "left_y %u", opposite.left_y);
}

/** SDL's right Y DOES have a `~` (righty:a3~), so this one stays unflipped. */
static void test_c_stick_up_stays_high_because_sdl_inverts_it(void) {
    uint8_t gc[8];
    rest(gc);
    gc[4] = 208;  // right
    gc[5] = 208;  // up
    const sagebox_gamepad_report_t out = convert(gc);
    CHECK(out.right_x > 128, "right_x %u", out.right_x);
    CHECK(out.right_y > 128, "right_y %u", out.right_y);
}

/**
 * A GameCube stick physically stops around 100 from centre, and Ship reads the
 * full axis as full tilt. Unscaled, a pinned stick is only ~79%.
 */
static void test_a_full_physical_tilt_reaches_the_end_of_the_axis(void) {
    uint8_t gc[8];
    rest(gc);
    gc[2] = 128 + 100;
    gc[3] = 128 + 100;
    const sagebox_gamepad_report_t out = convert(gc);
    CHECK(out.left_x >= 250, "left_x %u", out.left_x);
    CHECK(out.left_y <= 5, "left_y %u", out.left_y);
}

static void test_extremes_clamp_instead_of_wrapping(void) {
    uint8_t gc[8];
    rest(gc);
    gc[2] = 255;
    gc[3] = 0;
    gc[4] = 0;
    gc[5] = 255;
    const sagebox_gamepad_report_t out = convert(gc);
    CHECK(out.left_x == 255, "left_x %u", out.left_x);
    CHECK(out.left_y == 255, "left_y %u", out.left_y);
    CHECK(out.right_x == 0, "right_x %u", out.right_x);
    CHECK(out.right_y == 255, "right_y %u", out.right_y);
}

/**
 * A released GameCube trigger does not read 0: this controller rests at 27-28.
 * macOS turns the trigger into an on/off button with a low threshold, so that
 * rest value showed up in Ship as R and Z held down (bench, 2026-11-01).
 */
static void test_a_resting_trigger_reports_zero(void) {
    uint8_t gc[8];
    rest(gc);
    gc[6] = 0x1c;  // Captured off the real controller.
    gc[7] = 0x1b;
    sagebox_gamepad_report_t out = convert(gc);
    CHECK(out.left_trigger == 0, "lt %u", out.left_trigger);
    CHECK(out.right_trigger == 0, "rt %u", out.right_trigger);

    // Worn or third-party triggers rest higher. The same 25% Ship uses for a press.
    rest(gc);
    gc[6] = 64;
    gc[7] = 64;
    out = convert(gc);
    CHECK(out.left_trigger == 0, "lt %u", out.left_trigger);
    CHECK(out.right_trigger == 0, "rt %u", out.right_trigger);
}

static void test_trigger_travel_past_rest_is_rescaled_to_the_whole_range(void) {
    uint8_t gc[8];
    rest(gc);
    gc[6] = 65;
    gc[7] = 255;
    sagebox_gamepad_report_t out = convert(gc);
    CHECK(out.left_trigger > 0 && out.left_trigger < 5, "lt %u", out.left_trigger);
    CHECK(out.right_trigger == 255, "rt %u", out.right_trigger);
    CHECK(out.buttons == 0, "buttons 0x%02x", out.buttons);

    // Halfway through the live range is about halfway on the axis, and rising.
    rest(gc);
    gc[6] = 160;
    gc[7] = 200;
    out = convert(gc);
    CHECK(out.left_trigger > 118 && out.left_trigger < 138, "lt %u", out.left_trigger);
    CHECK(out.right_trigger > out.left_trigger, "rt %u lt %u", out.right_trigger,
          out.left_trigger);
}

static void test_a_trigger_click_is_full_travel(void) {
    uint8_t gc[8];
    sagebox_gamepad_report_t out;

    // A worn trigger can click at a low analog value, and Ship only sees the axis.
    rest(gc);
    gc[1] |= B1_L;
    gc[6] = 100;
    out = convert(gc);
    CHECK(out.left_trigger == 255, "lt %u", out.left_trigger);
    CHECK(out.buttons == (1u << 4), "L 0x%02x", out.buttons);

    rest(gc);
    gc[1] |= B1_R;
    gc[7] = 100;
    out = convert(gc);
    CHECK(out.right_trigger == 255, "rt %u", out.right_trigger);
    CHECK(out.buttons == (1u << 5), "R 0x%02x", out.buttons);
}

int main(void) {
    test_report_is_exactly_the_bytes_the_descriptor_declares();
    test_neutral_is_centred_with_nothing_held();
    test_a_resting_controller_equals_neutral();
    test_each_button_lands_in_the_slot_sdl_reads_it_from();
    test_the_always_set_wire_bit_presses_nothing();
    test_dpad_becomes_a_hat();
    test_left_stick_up_is_low_and_right_is_high();
    test_c_stick_up_stays_high_because_sdl_inverts_it();
    test_a_full_physical_tilt_reaches_the_end_of_the_axis();
    test_extremes_clamp_instead_of_wrapping();
    test_a_resting_trigger_reports_zero();
    test_trigger_travel_past_rest_is_rescaled_to_the_whole_range();
    test_a_trigger_click_is_full_travel();

    printf("%d checks, %d failures\n", checks, failures);
    return failures == 0 ? 0 : 1;
}
