// USB descriptors: the SDK's stdio_usb device, plus one HID gamepad per front port.
//
// This replaces stdio_usb_descriptors.c (PICO_STDIO_USB_USE_DEFAULT_DESCRIPTORS=0
// in CMakeLists.txt) and otherwise keeps everything the SDK set up: stdio over
// CDC for the Pi's frames, the background task that runs TinyUSB, and both ways
// of getting into BOOTSEL without opening the box.
//
// THE IDS ARE LOAD-BEARING, and they are not ours. Ship of Harkinian lists a
// device only if SDL has a mapping for it, so this borrows the ids of a controller
// whose macOS mapping is built into SDL: see sagebox_gamepad.h. Stock Ship then
// lists the box with nothing installed on the Mac, at the cost of three things:
//
//   - bcdDevice is the mapping's version field, not a Sagebox version. SDL 2.32
//     still matches on VID:PID if it differs; 0x0288 makes the match exact.
//   - It is no longer 2e8a:0009. The Pi's /dev/pico udev rule has to match
//     0926:8888 (pi-sc64 modules/joybus-bridge.nix), and `picotool load -f` now
//     needs `--vid 0x0926 --pid 0x8888`.

#include "sagebox_usb.h"

#include <hardware/sync.h>
#include <pico/stdio_usb.h>
#include <pico/unique_id.h>
#include <pico/usb_reset.h>

#include "tusb.h"

#if PICO_STDIO_USB_USE_DEFAULT_DESCRIPTORS
#error "SageboxBridge provides its own USB descriptors; see CMakeLists.txt"
#endif
#if !PICO_ENABLE_USB_RESET_VIA_VENDOR_INTERFACE
#error "picotool's reset interface is how the box is reflashed with the lid on"
#endif

_Static_assert(CFG_TUD_HID == SAGEBOX_USB_GAMEPAD_COUNT,
               "CFG_TUD_HID must be set in CMakeLists.txt");

#define SAGEBOX_USB_VID 0x0926u
#define SAGEBOX_USB_PID 0x8888u
/** The SDL mapping's version field, not a Sagebox version. See the note at the top. */
#define SAGEBOX_USB_BCD_DEVICE 0x0288u

#define ITF_CDC 0  // two interfaces
#define ITF_RPI_RESET 2
#define ITF_GAMEPAD_GC 3
#define ITF_GAMEPAD_N64 4
#define ITF_COUNT 5
_Static_assert(ITF_RPI_RESET == PICO_USB_RESET_MS_OS_20_DESCRIPTOR_ITF,
               "the SDK's MS OS 2.0 descriptor names this interface number");

#define EP_CDC_CMD 0x81
#define EP_CDC_OUT 0x02
#define EP_CDC_IN 0x82
#define EP_GAMEPAD_GC_IN 0x83
#define EP_GAMEPAD_N64_IN 0x84

#define EP_CDC_CMD_SIZE 8
#define EP_CDC_DATA_SIZE 64
#define EP_GAMEPAD_SIZE 16
#define GAMEPAD_POLL_INTERVAL_MS 1

#define MAX_POWER_MA 250

enum {
    STR_LANGUAGE = 0,
    STR_MANUFACTURER,
    STR_PRODUCT,
    STR_SERIAL,
    STR_CDC,
    STR_RPI_RESET,
    STR_GAMEPAD_GC,
    STR_GAMEPAD_N64,
    STR_COUNT,
};

/**
 * Six axes, a hat, eight buttons. This order is sagebox_gamepad_report_t's order.
 *
 * The axes are declared in usage order on purpose: SDL's macOS driver numbers them
 * by usage, not by position in the report.
 *
 * THE TWO PADS DIFFER ONLY IN `top_usage`, AND THAT IS LOAD-BEARING. Everything
 * SDL can use to tell two pads apart on macOS (ids, version, product string) is
 * device-wide, so two pads on the same route are indistinguishable. Each one gets
 * its name a different way instead:
 *
 *   - Port 1 (GameCube) is a Multi-axis Controller, which macOS 14.4's
 *     GameController framework leaves alone and SDL's IOKit driver accepts. Its
 *     triggers stay analog. SDL names it from the mapping, so a stock host shows
 *     the borrowed name and the bundled gamecontrollerdb.txt makes it
 *     "Sagebox (Port 1)".
 *   - Port 2 (N64) is a Game Pad, which that framework claims. SDL names it from
 *     the device's product string, "Sagebox (Port 2)". The framework reduces
 *     triggers to on/off buttons, which costs an N64 pad nothing.
 *
 * Keep them this way round: the GameCube is the only port with analog triggers.
 * They cannot both be Game Pads either way: the framework builds one logical
 * controller per USB serial number, so that collapsed into one pad on the bench.
 */
#define GAMEPAD_REPORT_DESCRIPTOR(top_usage)                                    \
    HID_USAGE_PAGE(HID_USAGE_PAGE_DESKTOP),                                     \
    HID_USAGE(top_usage),                                                       \
    HID_COLLECTION(HID_COLLECTION_APPLICATION),                                 \
                                                                                \
    HID_USAGE(HID_USAGE_DESKTOP_X),                                             \
    HID_USAGE(HID_USAGE_DESKTOP_Y),                                             \
    HID_USAGE(HID_USAGE_DESKTOP_Z),                                             \
    HID_USAGE(HID_USAGE_DESKTOP_RX),                                            \
    HID_USAGE(HID_USAGE_DESKTOP_RY),                                            \
    HID_USAGE(HID_USAGE_DESKTOP_RZ),                                            \
    HID_LOGICAL_MIN(0x00),                                                      \
    HID_LOGICAL_MAX_N(0x00FF, 2),                                               \
    HID_REPORT_SIZE(8),                                                         \
    HID_REPORT_COUNT(6),                                                        \
    HID_INPUT(HID_DATA | HID_VARIABLE | HID_ABSOLUTE),                          \
                                                                                \
    HID_USAGE(HID_USAGE_DESKTOP_HAT_SWITCH),                                    \
    HID_LOGICAL_MIN(0),                                                         \
    HID_LOGICAL_MAX(7),                                                         \
    HID_PHYSICAL_MIN(0),                                                        \
    HID_PHYSICAL_MAX_N(315, 2),                                                 \
    HID_UNIT_N(0x0014, 2), /* degrees */                                        \
    HID_REPORT_SIZE(8),                                                         \
    HID_REPORT_COUNT(1),                                                        \
    HID_INPUT(HID_DATA | HID_VARIABLE | HID_ABSOLUTE | HID_NULL_STATE),         \
    HID_UNIT(0),                                                                \
    HID_PHYSICAL_MIN(0),                                                        \
    HID_PHYSICAL_MAX(0),                                                        \
                                                                                \
    HID_USAGE_PAGE(HID_USAGE_PAGE_BUTTON),                                      \
    HID_USAGE_MIN(1),                                                           \
    HID_USAGE_MAX(8),                                                           \
    HID_LOGICAL_MIN(0),                                                         \
    HID_LOGICAL_MAX(1),                                                         \
    HID_REPORT_SIZE(1),                                                         \
    HID_REPORT_COUNT(8),                                                        \
    HID_INPUT(HID_DATA | HID_VARIABLE | HID_ABSOLUTE),                          \
                                                                                \
    HID_COLLECTION_END

static const uint8_t GC_REPORT_DESCRIPTOR[] = {
    GAMEPAD_REPORT_DESCRIPTOR(HID_USAGE_DESKTOP_MULTI_AXIS_CONTROLLER),
};

static const uint8_t N64_REPORT_DESCRIPTOR[] = {
    GAMEPAD_REPORT_DESCRIPTOR(HID_USAGE_DESKTOP_GAMEPAD),
};

#define CONFIG_TOTAL_LEN \
    (TUD_CONFIG_DESC_LEN + TUD_CDC_DESC_LEN + TUD_RPI_RESET_DESC_LEN + 2 * TUD_HID_DESC_LEN)

static const uint8_t CONFIG_DESCRIPTOR[CONFIG_TOTAL_LEN] = {
    TUD_CONFIG_DESCRIPTOR(1, ITF_COUNT, STR_LANGUAGE, CONFIG_TOTAL_LEN, 0, MAX_POWER_MA),

    TUD_CDC_DESCRIPTOR(ITF_CDC, STR_CDC, EP_CDC_CMD, EP_CDC_CMD_SIZE, EP_CDC_OUT, EP_CDC_IN,
                       EP_CDC_DATA_SIZE),

    TUD_RPI_RESET_DESCRIPTOR(ITF_RPI_RESET, STR_RPI_RESET),

    TUD_HID_DESCRIPTOR(ITF_GAMEPAD_GC, STR_GAMEPAD_GC, HID_ITF_PROTOCOL_NONE,
                       sizeof(GC_REPORT_DESCRIPTOR), EP_GAMEPAD_GC_IN, EP_GAMEPAD_SIZE,
                       GAMEPAD_POLL_INTERVAL_MS),

    TUD_HID_DESCRIPTOR(ITF_GAMEPAD_N64, STR_GAMEPAD_N64, HID_ITF_PROTOCOL_NONE,
                       sizeof(N64_REPORT_DESCRIPTOR), EP_GAMEPAD_N64_IN, EP_GAMEPAD_SIZE,
                       GAMEPAD_POLL_INTERVAL_MS),
};

static const tusb_desc_device_t DEVICE_DESCRIPTOR = {
    .bLength = sizeof(tusb_desc_device_t),
    .bDescriptorType = TUSB_DESC_DEVICE,
    // 2.1 because the SDK's reset interface answers a BOS request, as stdio's own
    // descriptors do.
    .bcdUSB = 0x0210,
    .bDeviceClass = TUSB_CLASS_MISC,
    .bDeviceSubClass = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor = SAGEBOX_USB_VID,
    .idProduct = SAGEBOX_USB_PID,
    .bcdDevice = SAGEBOX_USB_BCD_DEVICE,
    .iManufacturer = STR_MANUFACTURER,
    .iProduct = STR_PRODUCT,
    .iSerialNumber = STR_SERIAL,
    .bNumConfigurations = 1,
};

const uint8_t *tud_descriptor_device_cb(void) { return (const uint8_t *)&DEVICE_DESCRIPTOR; }

const uint8_t *tud_descriptor_configuration_cb(__unused uint8_t index) { return CONFIG_DESCRIPTOR; }

const uint8_t *tud_hid_descriptor_report_cb(uint8_t instance) {
    return instance == 0 ? GC_REPORT_DESCRIPTOR : N64_REPORT_DESCRIPTOR;
}

const uint16_t *tud_descriptor_string_cb(uint8_t index, __unused uint16_t langid) {
    static const char *const STRINGS[STR_COUNT] = {
        [STR_MANUFACTURER] = "Sagebox",
        // macOS gives this to both HID interfaces, but only Port 2 is named from it.
        // Empty does not fall back to the interface strings: the name comes back null.
        [STR_PRODUCT] = "Sagebox (Port 2)",
        [STR_CDC] = "Sagebox Link",
        [STR_RPI_RESET] = "Reset",
        [STR_GAMEPAD_GC] = "Sagebox (Port 1)",
        [STR_GAMEPAD_N64] = "Sagebox (Port 2)",
    };
    static char serial[PICO_UNIQUE_BOARD_ID_SIZE_BYTES * 2 + 1];
    static uint16_t descriptor[32];
    enum { MAX_CHARS = sizeof(descriptor) / sizeof(descriptor[0]) - 1 };

    if (!serial[0]) pico_get_unique_board_id_string(serial, sizeof(serial));

    uint8_t len = 0;
    if (index == STR_LANGUAGE) {
        descriptor[1] = 0x0409;  // English
        len = 1;
    } else {
        if (index >= STR_COUNT) return NULL;
        const char *text = index == STR_SERIAL ? serial : STRINGS[index];
        while (len < MAX_CHARS && text[len]) {
            descriptor[1 + len] = (uint8_t)text[len];
            len++;
        }
    }

    descriptor[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2 * len + 2));
    return descriptor;
}

// The gamepad has nothing to say to a host beyond its input reports.

uint16_t tud_hid_get_report_cb(__unused uint8_t instance, __unused uint8_t report_id,
                               __unused hid_report_type_t report_type, __unused uint8_t *buffer,
                               __unused uint16_t reqlen) {
    return 0;
}

void tud_hid_set_report_cb(__unused uint8_t instance, __unused uint8_t report_id,
                           __unused hid_report_type_t report_type,
                           __unused const uint8_t *buffer, __unused uint16_t bufsize) {}

bool sagebox_usb_send_gamepad(uint8_t pad, const sagebox_gamepad_report_t *report) {
    // TinyUSB is not re-entrant, and the SDK runs tud_task() from a low-priority
    // IRQ on this same core, guarded by a mutex private to stdio_usb.c. Masking
    // interrupts keeps that task from landing inside this call; core 1 never
    // touches USB. It is a queue-and-return, so the window is microseconds.
    const uint32_t irq_state = save_and_disable_interrupts();
    const bool sent = tud_hid_n_ready(pad) && tud_hid_n_report(pad, 0, report, sizeof(*report));
    restore_interrupts(irq_state);
    return sent;
}
