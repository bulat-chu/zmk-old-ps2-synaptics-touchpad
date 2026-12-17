/*
 * Windows Precision Touchpad USB interface, see include/zmk/touchpad_ptp.h.
 *
 * Structure follows Microsoft's "Windows Precision Touchpad" documentation: a Touch Pad collection
 * (3 finger contacts per report, "parallel mode", plus the capabilities and certification feature
 * reports), a Configuration collection (input mode, selective reporting) and a Mouse collection
 * that is only there for completeness: in mouse mode the touchpad driver uses ZMK's own mouse.
 */

#include <errno.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <zmk/touchpad_ptp.h>

#ifndef PTP_HOST_TEST
#include <zephyr/usb/usb_device.h>
#include <zephyr/usb/class/usb_hid.h>
#include <zmk/event_manager.h>
#include <zmk/events/usb_conn_state_changed.h>
#include <zmk/usb.h>
#endif

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#ifndef PTP_HOST_TEST
#if !defined(CONFIG_USB_HID_DEVICE_COUNT) || CONFIG_USB_HID_DEVICE_COUNT < 2
#error "The touchpad PTP interface is a second USB HID device: set CONFIG_USB_HID_DEVICE_COUNT=2"
#endif
#if defined(CONFIG_HID_INTERRUPT_EP_MPS) && CONFIG_HID_INTERRUPT_EP_MPS < 32
#error "A PTP report is 20 bytes: set CONFIG_HID_INTERRUPT_EP_MPS=64"
#endif
#endif

/*
 * Geometry of the (first) touchpad: devicetree properties of the touchpad node, the Kconfig values are
 * the defaults. The report descriptor is built at compile time.
 */
#ifdef PTP_HOST_TEST
#define PTP_X_MIN CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_X_MIN
#define PTP_X_MAX CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_X_MAX
#define PTP_Y_MIN CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_Y_MIN
#define PTP_Y_MAX CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_Y_MAX
#define PTP_WIDTH_MM10 CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_PTP_WIDTH_MM10
#define PTP_HEIGHT_MM10 CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_PTP_HEIGHT_MM10
#else
#define PTP_NODE DT_INST(0, zmk_input_touchpad_synaptics_ps2)
#define PTP_X_MIN DT_PROP_OR(PTP_NODE, x_min, CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_X_MIN)
#define PTP_X_MAX DT_PROP_OR(PTP_NODE, x_max, CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_X_MAX)
#define PTP_Y_MIN DT_PROP_OR(PTP_NODE, y_min, CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_Y_MIN)
#define PTP_Y_MAX DT_PROP_OR(PTP_NODE, y_max, CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_Y_MAX)
#define PTP_WIDTH_MM10 \
    DT_PROP_OR(PTP_NODE, ptp_width_mm10, CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_PTP_WIDTH_MM10)
#define PTP_HEIGHT_MM10 \
    DT_PROP_OR(PTP_NODE, ptp_height_mm10, CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_PTP_HEIGHT_MM10)
#endif

#define PTP_X_LOGICAL_MAX (PTP_X_MAX - PTP_X_MIN)
#define PTP_Y_LOGICAL_MAX (PTP_Y_MAX - PTP_Y_MIN)

#define LE16(v) ((v) & 0xff), (((v) >> 8) & 0xff)

/* report IDs of this interface (independent of ZMK's HID_0 interface) */
#define REPORT_ID_TOUCHPAD 0x01
#define REPORT_ID_MOUSE 0x02
#define REPORT_ID_INPUT_MODE 0x03
#define REPORT_ID_FUNCTION_SWITCH 0x04
#define REPORT_ID_MAX_COUNT 0x05
#define REPORT_ID_PTPHQA 0x06
#define REPORT_ID_LATENCY 0x07

#define PTP_INPUT_MODE_MOUSE 0
#define PTP_INPUT_MODE_TOUCHPAD 3

#define PTP_PAD_TYPE_DISCRETE 2 /* the surface does not click, the buttons are separate */

/* one finger contact: confidence, tip, contact id (2 bits), x, y (16 bits each) */
#define PTP_CONTACT                                                                                \
    0x05, 0x0d,       /*   USAGE_PAGE (Digitizers): the page was left on Generic Desktop by X/Y */ \
        0x09, 0x22,   /*   USAGE (Finger) */                                                       \
        0xa1, 0x02,   /*   COLLECTION (Logical) */                                                 \
        0x15, 0x00,   /*     LOGICAL_MINIMUM (0) */                                                \
        0x25, 0x01,   /*     LOGICAL_MAXIMUM (1) */                                                \
        0x09, 0x47,   /*     USAGE (Confidence) */                                                 \
        0x09, 0x42,   /*     USAGE (Tip switch) */                                                 \
        0x95, 0x02,   /*     REPORT_COUNT (2) */                                                   \
        0x75, 0x01,   /*     REPORT_SIZE (1) */                                                    \
        0x81, 0x02,   /*     INPUT (Data,Var,Abs) */                                               \
        0x95, 0x01,   /*     REPORT_COUNT (1) */                                                   \
        0x75, 0x02,   /*     REPORT_SIZE (2) */                                                    \
        0x25, 0x02,   /*     LOGICAL_MAXIMUM (2) */                                                \
        0x09, 0x51,   /*     USAGE (Contact Identifier) */                                         \
        0x81, 0x02,   /*     INPUT (Data,Var,Abs) */                                               \
        0x75, 0x01,   /*     REPORT_SIZE (1) */                                                    \
        0x95, 0x04,   /*     REPORT_COUNT (4) */                                                   \
        0x81, 0x03,   /*     INPUT (Cnst,Var,Abs) */                                               \
        0x05, 0x01,   /*     USAGE_PAGE (Generic Desktop) */                                       \
        0x15, 0x00,   /*     LOGICAL_MINIMUM (0) */                                                \
        0x75, 0x10,   /*     REPORT_SIZE (16) */                                                   \
        0x55, 0x0e,   /*     UNIT_EXPONENT (-2) */                                                 \
        0x65, 0x11,   /*     UNIT (Centimeter, SI linear) */                                       \
        0x35, 0x00,   /*     PHYSICAL_MINIMUM (0) */                                               \
        0x95, 0x01,   /*     REPORT_COUNT (1) */                                                   \
        0x26, LE16(PTP_X_LOGICAL_MAX), /* LOGICAL_MAXIMUM (x) */                                   \
        0x46, LE16(PTP_WIDTH_MM10),    /* PHYSICAL_MAXIMUM (width, 0.1 mm) */                      \
        0x09, 0x30,   /*     USAGE (X) */                                                          \
        0x81, 0x02,   /*     INPUT (Data,Var,Abs) */                                               \
        0x26, LE16(PTP_Y_LOGICAL_MAX), /* LOGICAL_MAXIMUM (y) */                                   \
        0x46, LE16(PTP_HEIGHT_MM10),   /* PHYSICAL_MAXIMUM (height, 0.1 mm) */                     \
        0x09, 0x31,   /*     USAGE (Y) */                                                          \
        0x81, 0x02,   /*     INPUT (Data,Var,Abs) */                                               \
        0xc0          /*   END_COLLECTION */

static const uint8_t ptp_report_desc[] = {
    /* ---- Touch Pad top-level collection ---- */
    0x05, 0x0d,                   /* USAGE_PAGE (Digitizers) */
    0x09, 0x05,                   /* USAGE (Touch Pad) */
    0xa1, 0x01,                   /* COLLECTION (Application) */
    0x85, REPORT_ID_TOUCHPAD,     /*   REPORT_ID */
    PTP_CONTACT,
    PTP_CONTACT,
    PTP_CONTACT,
    0x55, 0x0c,                   /*   UNIT_EXPONENT (-4) */
    0x66, 0x01, 0x10,             /*   UNIT (Seconds) */
    0x47, 0xff, 0xff, 0x00, 0x00, /*   PHYSICAL_MAXIMUM (65535) */
    0x27, 0xff, 0xff, 0x00, 0x00, /*   LOGICAL_MAXIMUM (65535) */
    0x75, 0x10,                   /*   REPORT_SIZE (16) */
    0x95, 0x01,                   /*   REPORT_COUNT (1) */
    0x05, 0x0d,                   /*   USAGE_PAGE (Digitizers) */
    0x09, 0x56,                   /*   USAGE (Scan Time) */
    0x81, 0x02,                   /*   INPUT (Data,Var,Abs) */
    0x09, 0x54,                   /*   USAGE (Contact count) */
    0x25, 0x7f,                   /*   LOGICAL_MAXIMUM (127) */
    0x95, 0x01,                   /*   REPORT_COUNT (1) */
    0x75, 0x08,                   /*   REPORT_SIZE (8) */
    0x81, 0x02,                   /*   INPUT (Data,Var,Abs) */
    0x05, 0x09,                   /*   USAGE_PAGE (Button) */
    0x09, 0x01,                   /*   USAGE (Button 1) */
    0x09, 0x02,                   /*   USAGE (Button 2) */
    0x09, 0x03,                   /*   USAGE (Button 3) */
    0x25, 0x01,                   /*   LOGICAL_MAXIMUM (1) */
    0x75, 0x01,                   /*   REPORT_SIZE (1) */
    0x95, 0x03,                   /*   REPORT_COUNT (3) */
    0x81, 0x02,                   /*   INPUT (Data,Var,Abs) */
    0x95, 0x05,                   /*   REPORT_COUNT (5) */
    0x81, 0x03,                   /*   INPUT (Cnst,Var,Abs) */
    0x05, 0x0d,                   /*   USAGE_PAGE (Digitizer) */
    0x85, REPORT_ID_MAX_COUNT,    /*   REPORT_ID (Feature) */
    0x09, 0x55,                   /*   USAGE (Contact Count Maximum) */
    0x09, 0x59,                   /*   USAGE (Pad Type) */
    0x75, 0x04,                   /*   REPORT_SIZE (4) */
    0x95, 0x02,                   /*   REPORT_COUNT (2) */
    0x25, 0x0f,                   /*   LOGICAL_MAXIMUM (15) */
    0xb1, 0x02,                   /*   FEATURE (Data,Var,Abs) */
    0x06, 0x00, 0xff,             /*   USAGE_PAGE (Vendor Defined) */
    0x85, REPORT_ID_PTPHQA,       /*   REPORT_ID (PTPHQA, certification status) */
    0x09, 0xc5,                   /*   USAGE (Vendor Usage 0xC5) */
    0x15, 0x00,                   /*   LOGICAL_MINIMUM (0) */
    0x26, 0xff, 0x00,             /*   LOGICAL_MAXIMUM (255) */
    0x75, 0x08,                   /*   REPORT_SIZE (8) */
    0x96, 0x00, 0x01,             /*   REPORT_COUNT (256) */
    0xb1, 0x02,                   /*   FEATURE (Data,Var,Abs) */
    0x05, 0x0d,                   /*   USAGE_PAGE (Digitizer) */
    0x85, REPORT_ID_LATENCY,      /*   REPORT_ID (Latency) */
    0x09, 0x60,                   /*   USAGE (Latency Mode) */
    0x75, 0x01,                   /*   REPORT_SIZE (1) */
    0x95, 0x01,                   /*   REPORT_COUNT (1) */
    0x15, 0x00,                   /*   LOGICAL_MINIMUM (0) */
    0x25, 0x01,                   /*   LOGICAL_MAXIMUM (1) */
    0xb1, 0x02,                   /*   FEATURE (Data,Var,Abs) */
    0x95, 0x07,                   /*   REPORT_COUNT (7) */
    0xb1, 0x03,                   /*   FEATURE (Cnst,Var,Abs) */
    0xc0,                         /* END_COLLECTION */

    /* ---- Configuration top-level collection ---- */
    0x05, 0x0d,                   /* USAGE_PAGE (Digitizer) */
    0x09, 0x0e,                   /* USAGE (Configuration) */
    0xa1, 0x01,                   /* COLLECTION (Application) */
    0x85, REPORT_ID_INPUT_MODE,   /*   REPORT_ID (Feature) */
    0x09, 0x22,                   /*   USAGE (Finger) */
    0xa1, 0x02,                   /*   COLLECTION (Logical) */
    0x09, 0x52,                   /*     USAGE (Input Mode) */
    0x15, 0x00,                   /*     LOGICAL_MINIMUM (0) */
    0x25, 0x0a,                   /*     LOGICAL_MAXIMUM (10) */
    0x75, 0x08,                   /*     REPORT_SIZE (8) */
    0x95, 0x01,                   /*     REPORT_COUNT (1) */
    0xb1, 0x02,                   /*     FEATURE (Data,Var,Abs) */
    0xc0,                         /*   END_COLLECTION */
    0x09, 0x22,                   /*   USAGE (Finger) */
    0xa1, 0x00,                   /*   COLLECTION (Physical) */
    0x85, REPORT_ID_FUNCTION_SWITCH, /* REPORT_ID (Feature) */
    0x09, 0x57,                   /*     USAGE (Surface switch) */
    0x09, 0x58,                   /*     USAGE (Button switch) */
    0x75, 0x01,                   /*     REPORT_SIZE (1) */
    0x95, 0x02,                   /*     REPORT_COUNT (2) */
    0x25, 0x01,                   /*     LOGICAL_MAXIMUM (1) */
    0xb1, 0x02,                   /*     FEATURE (Data,Var,Abs) */
    0x95, 0x06,                   /*     REPORT_COUNT (6) */
    0xb1, 0x03,                   /*     FEATURE (Cnst,Var,Abs) */
    0xc0,                         /*   END_COLLECTION */
    0xc0,                         /* END_COLLECTION */

    /* ---- Mouse top-level collection (not used: mouse mode goes through ZMK's mouse) ---- */
    0x05, 0x01,                   /* USAGE_PAGE (Generic Desktop) */
    0x09, 0x02,                   /* USAGE (Mouse) */
    0xa1, 0x01,                   /* COLLECTION (Application) */
    0x85, REPORT_ID_MOUSE,        /*   REPORT_ID (Mouse) */
    0x09, 0x01,                   /*   USAGE (Pointer) */
    0xa1, 0x00,                   /*   COLLECTION (Physical) */
    0x05, 0x09,                   /*     USAGE_PAGE (Button) */
    0x19, 0x01,                   /*     USAGE_MINIMUM (Button 1) */
    0x29, 0x02,                   /*     USAGE_MAXIMUM (Button 2) */
    0x15, 0x00,                   /*     LOGICAL_MINIMUM (0) */
    0x25, 0x01,                   /*     LOGICAL_MAXIMUM (1) */
    0x75, 0x01,                   /*     REPORT_SIZE (1) */
    0x95, 0x02,                   /*     REPORT_COUNT (2) */
    0x81, 0x02,                   /*     INPUT (Data,Var,Abs) */
    0x95, 0x06,                   /*     REPORT_COUNT (6) */
    0x81, 0x03,                   /*     INPUT (Cnst,Var,Abs) */
    0x05, 0x01,                   /*     USAGE_PAGE (Generic Desktop) */
    0x09, 0x30,                   /*     USAGE (X) */
    0x09, 0x31,                   /*     USAGE (Y) */
    0x15, 0x81,                   /*     LOGICAL_MINIMUM (-127) */
    0x25, 0x7f,                   /*     LOGICAL_MAXIMUM (127) */
    0x75, 0x08,                   /*     REPORT_SIZE (8) */
    0x95, 0x02,                   /*     REPORT_COUNT (2) */
    0x81, 0x06,                   /*     INPUT (Data,Var,Rel) */
    0xc0,                         /*   END_COLLECTION */
    0xc0,                         /* END_COLLECTION */
};

const uint8_t *zmk_touchpad_ptp_descriptor(unsigned int *size) {
    *size = sizeof(ptp_report_desc);
    return ptp_report_desc;
}

/* The default certification blob that Microsoft documents for devices without a signed one. */
static const uint8_t ptp_certification_blob[256] = {
    0xfc, 0x28, 0xfe, 0x84, 0x40, 0xcb, 0x9a, 0x87, 0x0d, 0xbe, 0x57, 0x3c, 0xb6, 0x70, 0x09, 0x88,
    0x07, 0x97, 0x2d, 0x2b, 0xe3, 0x38, 0x34, 0xb6, 0x6c, 0xed, 0xb0, 0xf7, 0xe5, 0x9c, 0xf6, 0xc2,
    0x2e, 0x84, 0x1b, 0xe8, 0xb4, 0x51, 0x78, 0x43, 0x1f, 0x28, 0x4b, 0x7c, 0x2d, 0x53, 0xaf, 0xfc,
    0x47, 0x70, 0x1b, 0x59, 0x6f, 0x74, 0x43, 0xc4, 0xf3, 0x47, 0x18, 0x53, 0x1a, 0xa2, 0xa1, 0x71,
    0xc7, 0x95, 0x0e, 0x31, 0x55, 0x21, 0xd3, 0xb5, 0x1e, 0xe9, 0x0c, 0xba, 0xec, 0xb8, 0x89, 0x19,
    0x3e, 0xb3, 0xaf, 0x75, 0x81, 0x9d, 0x53, 0xb9, 0x41, 0x57, 0xf4, 0x6d, 0x39, 0x25, 0x29, 0x7c,
    0x87, 0xd9, 0xb4, 0x98, 0x45, 0x7d, 0xa7, 0x26, 0x9c, 0x65, 0x3b, 0x85, 0x68, 0x89, 0xd7, 0x3b,
    0xbd, 0xff, 0x14, 0x67, 0xf2, 0x2b, 0xf0, 0x2a, 0x41, 0x54, 0xf0, 0xfd, 0x2c, 0x66, 0x7c, 0xf8,
    0xc0, 0x8f, 0x33, 0x13, 0x03, 0xf1, 0xd3, 0xc1, 0x0b, 0x89, 0xd9, 0x1b, 0x62, 0xcd, 0x51, 0xb7,
    0x80, 0xb8, 0xaf, 0x3a, 0x10, 0xc1, 0x8a, 0x5b, 0xe8, 0x8a, 0x56, 0xf0, 0x8c, 0xaa, 0xfa, 0x35,
    0xe9, 0x42, 0xc4, 0xd8, 0x55, 0xc3, 0x38, 0xcc, 0x2b, 0x53, 0x5c, 0x69, 0x52, 0xd5, 0xc8, 0x73,
    0x02, 0x38, 0x7c, 0x73, 0xb6, 0x41, 0xe7, 0xff, 0x05, 0xd8, 0x2b, 0x79, 0x9a, 0xe2, 0x34, 0x60,
    0x8f, 0xa3, 0x32, 0x1f, 0x09, 0x78, 0x62, 0xbc, 0x80, 0xe3, 0x0f, 0xbd, 0x65, 0x20, 0x08, 0x13,
    0xc1, 0xe2, 0xee, 0x53, 0x2d, 0x86, 0x7e, 0xa7, 0x5a, 0xc5, 0xd3, 0x7d, 0x98, 0xbe, 0x31, 0x48,
    0x1f, 0xfb, 0xda, 0xaf, 0xa2, 0xa8, 0x6a, 0x89, 0xd6, 0xbf, 0xf2, 0xd3, 0x32, 0x2a, 0x9a, 0xe4,
    0xcf, 0x17, 0xb7, 0xb8, 0xf4, 0xe1, 0x33, 0x08, 0x24, 0x8b, 0xc4, 0x43, 0xa5, 0xe5, 0x24, 0xc2,
};

/* ------------------------------------------------------------------ state and reports */

static volatile uint8_t input_mode = PTP_INPUT_MODE_MOUSE;
static volatile uint8_t function_switch = 0x03; /* bit 0 = surface contacts, bit 1 = buttons */
static volatile uint8_t latency_mode;

#define PTP_INPUT_REPORT_SIZE (1 + 3 * 5 + 2 + 1 + 1)

bool zmk_touchpad_ptp_active(void) { return input_mode == PTP_INPUT_MODE_TOUCHPAD; }

/* the input mode as the host sets it; anything but 3 means mouse mode */
void zmk_touchpad_ptp_set_mode(uint8_t mode) {
    const uint8_t m = mode == PTP_INPUT_MODE_TOUCHPAD ? PTP_INPUT_MODE_TOUCHPAD : PTP_INPUT_MODE_MOUSE;

    if (m != input_mode) {
        LOG_INF("PTP: input mode %d (%s)", m, m == PTP_INPUT_MODE_TOUCHPAD ? "touchpad" : "mouse");
    }
    input_mode = m;
}

/* build the input report (with the report id as the first byte); returns its length */
size_t zmk_touchpad_ptp_pack(const struct zmk_touchpad_ptp_frame *f, uint8_t *out) {
    size_t n = 0;

    out[n++] = REPORT_ID_TOUCHPAD;
    for (int i = 0; i < ZMK_TOUCHPAD_PTP_MAX_CONTACTS; i++) {
        const bool valid = (function_switch & 0x01) && i < f->count;
        const struct zmk_touchpad_ptp_contact *c = &f->contact[i];

        out[n++] = valid ? (uint8_t)((c->confidence ? 0x01 : 0) | (c->tip ? 0x02 : 0) |
                                     ((c->id & 0x03) << 2))
                         : 0;
        out[n++] = valid ? (c->x & 0xff) : 0;
        out[n++] = valid ? (c->x >> 8) : 0;
        out[n++] = valid ? (c->y & 0xff) : 0;
        out[n++] = valid ? (c->y >> 8) : 0;
    }
    out[n++] = f->scan_time & 0xff;
    out[n++] = f->scan_time >> 8;
    out[n++] = (function_switch & 0x01) ? f->count : 0;
    out[n++] = (function_switch & 0x02) ? (f->buttons & 0x07) : 0;
    return n;
}

/* feature report the host reads: returns its length (with the report id), or -ENOTSUP */
int zmk_touchpad_ptp_get_feature(uint8_t id, uint8_t *out) {
    switch (id) {
    case REPORT_ID_MAX_COUNT:
        out[0] = id;
        out[1] = (PTP_PAD_TYPE_DISCRETE << 4) | ZMK_TOUCHPAD_PTP_MAX_CONTACTS;
        return 2;
    case REPORT_ID_PTPHQA:
        out[0] = id;
        memcpy(&out[1], ptp_certification_blob, sizeof(ptp_certification_blob));
        return 1 + sizeof(ptp_certification_blob);
    case REPORT_ID_INPUT_MODE:
        out[0] = id;
        out[1] = input_mode;
        return 2;
    case REPORT_ID_FUNCTION_SWITCH:
        out[0] = id;
        out[1] = function_switch;
        return 2;
    case REPORT_ID_LATENCY:
        out[0] = id;
        out[1] = latency_mode;
        return 2;
    default:
        return -ENOTSUP;
    }
}

/* feature report the host writes (data[0] is the report id) */
int zmk_touchpad_ptp_set_feature(const uint8_t *data, size_t len) {
    if (len < 2) {
        return -EINVAL;
    }
    switch (data[0]) {
    case REPORT_ID_INPUT_MODE:
        zmk_touchpad_ptp_set_mode(data[1]);
        return 0;
    case REPORT_ID_FUNCTION_SWITCH:
        function_switch = data[1] & 0x03;
        return 0;
    case REPORT_ID_LATENCY:
        latency_mode = data[1] & 0x01;
        return 0;
    default:
        return -ENOTSUP;
    }
}

#ifdef PTP_HOST_TEST
void zmk_touchpad_ptp_get_stats(uint32_t *sent, uint32_t *errors, uint32_t *wait_timeouts,
                                uint32_t *dropped, uint32_t *forced) {
    *sent = *errors = *wait_timeouts = *dropped = *forced = 0;
}
#endif

#ifndef PTP_HOST_TEST

/* ------------------------------------------------------------------ USB glue */

static const struct device *hid_dev;
static K_SEM_DEFINE(hid_sem, 1, 1);
static volatile uint32_t stat_sent, stat_errors, stat_wait_timeouts, stat_dropped, stat_forced;

/* important frames in a row that found the endpoint busy before it is declared stuck */
#define PTP_STUCK_TIMEOUTS 5

static void in_ready_cb(const struct device *dev) { k_sem_give(&hid_sem); }

#define HID_GET_REPORT_TYPE_MASK 0xff00
#define HID_GET_REPORT_ID_MASK 0x00ff
#define HID_REPORT_TYPE_INPUT 0x100
#define HID_REPORT_TYPE_FEATURE 0x300

static int get_report_cb(const struct device *dev, struct usb_setup_packet *setup, int32_t *len,
                         uint8_t **data) {
    static uint8_t buf[1 + 256];
    const uint8_t id = setup->wValue & HID_GET_REPORT_ID_MASK;

    switch (setup->wValue & HID_GET_REPORT_TYPE_MASK) {
    case HID_REPORT_TYPE_FEATURE: {
        const int n = zmk_touchpad_ptp_get_feature(id, buf);

        if (n < 0) {
            return n;
        }
        *data = buf;
        *len = n;
        return 0;
    }
    case HID_REPORT_TYPE_INPUT:
        if (id == REPORT_ID_TOUCHPAD) { /* nothing on the pad */
            struct zmk_touchpad_ptp_frame empty = {0};

            *len = (int32_t)zmk_touchpad_ptp_pack(&empty, buf);
            *data = buf;
            return 0;
        }
        return -EINVAL;
    default:
        return -ENOTSUP;
    }
}

static int set_report_cb(const struct device *dev, struct usb_setup_packet *setup, int32_t *len,
                         uint8_t **data) {
    if ((setup->wValue & HID_GET_REPORT_TYPE_MASK) != HID_REPORT_TYPE_FEATURE) {
        return -ENOTSUP;
    }
    return zmk_touchpad_ptp_set_feature(*data, *len);
}

static const struct hid_ops ops = {
    .int_in_ready = in_ready_cb,
    .get_report = get_report_cb,
    .set_report = set_report_cb,
};

/* a frame the host must not miss: a contact leaves, the contact count changes or a button changes */
static bool ptp_frame_important(const struct zmk_touchpad_ptp_frame *f) {
    static uint8_t last_count, last_buttons;
    bool important = f->count != last_count || f->buttons != last_buttons;

    for (int i = 0; i < f->count && i < ZMK_TOUCHPAD_PTP_MAX_CONTACTS; i++) {
        if (!f->contact[i].tip) {
            important = true;
        }
    }
    last_count = f->count;
    last_buttons = f->buttons;
    return important;
}

int zmk_touchpad_ptp_send(const struct zmk_touchpad_ptp_frame *frame) {
    uint8_t buf[PTP_INPUT_REPORT_SIZE];
    const size_t len = zmk_touchpad_ptp_pack(frame, buf);
    static int consecutive_timeouts;

    if (hid_dev == NULL) {
        return -ENODEV;
    }
    switch (zmk_usb_get_status()) {
    case USB_DC_SUSPEND:
        return usb_wakeup_request();
    case USB_DC_ERROR:
    case USB_DC_RESET:
    case USB_DC_DISCONNECTED:
    case USB_DC_UNKNOWN:
        return -ENODEV;
    default:
        break;
    }

    /* Motion frames are replaceable (the next one carries the newer positions): if the endpoint is
     * still busy they are dropped. Frames that change the state (lift, count, buttons) wait longer
     * and are never dropped lightly. */
    const bool important = ptp_frame_important(frame);

    if (k_sem_take(&hid_sem, important ? K_MSEC(30) : K_NO_WAIT) != 0) {
        if (!important) {
            stat_dropped++;
            return -EBUSY;
        }
        stat_wait_timeouts++;
        if (++consecutive_timeouts < PTP_STUCK_TIMEOUTS) {
            return -EBUSY;
        }
        /* the host has not read the endpoint for a long time: assume the "ready" callback was lost
         * (bus reset) and try again from a clean state */
        consecutive_timeouts = 0;
        stat_forced++;
        k_sem_reset(&hid_sem);
    } else {
        consecutive_timeouts = 0;
    }
    const int err = hid_int_ep_write(hid_dev, buf, len, NULL);

    if (err) {
        stat_errors++;
        k_sem_give(&hid_sem);
    } else {
        stat_sent++;
    }
    return err;
}

void zmk_touchpad_ptp_get_stats(uint32_t *sent, uint32_t *errors, uint32_t *wait_timeouts,
                                uint32_t *dropped, uint32_t *forced) {
    *sent = stat_sent;
    *errors = stat_errors;
    *wait_timeouts = stat_wait_timeouts;
    *dropped = stat_dropped;
    *forced = stat_forced;
}

/* back to mouse mode when the host goes away or resets the bus: the mode is not persistent */
static int ptp_usb_listener(const zmk_event_t *eh) {
    const struct zmk_usb_conn_state_changed *ev = as_zmk_usb_conn_state_changed(eh);

    if (ev != NULL && ev->conn_state != ZMK_USB_CONN_HID) {
        zmk_touchpad_ptp_set_mode(PTP_INPUT_MODE_MOUSE);
        function_switch = 0x03;
    }
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(touchpad_ptp_usb, ptp_usb_listener);
ZMK_SUBSCRIPTION(touchpad_ptp_usb, zmk_usb_conn_state_changed);

static int touchpad_ptp_init(void) {
    hid_dev = device_get_binding(CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_PTP_HID_DEVICE);
    if (hid_dev == NULL) {
        LOG_ERR("PTP: no HID device \"%s\" (set CONFIG_USB_HID_DEVICE_COUNT=2)",
                CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_PTP_HID_DEVICE);
        return -EINVAL;
    }
    usb_hid_register_device(hid_dev, ptp_report_desc, sizeof(ptp_report_desc), &ops);
    usb_hid_init(hid_dev);
    return 0;
}

/* must run before ZMK enables USB (priority 96) */
SYS_INIT(touchpad_ptp_init, APPLICATION, CONFIG_ZMK_USB_HID_INIT_PRIORITY);

#endif /* PTP_HOST_TEST */
