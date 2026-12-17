/*
 * Windows Precision Touchpad (PTP) USB interface for the Synaptics PS/2 touchpad driver.
 *
 * A second USB HID interface (HID_1, next to ZMK's own HID_0) that looks like a precision
 * touchpad. The host decides which mode is used with the "input mode" feature report:
 *   mode 0 = mouse: the touchpad driver sends cursor / button / wheel events through ZMK as before,
 *   mode 3 = touchpad: the driver sends finger contacts through this interface and no mouse events.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#define ZMK_TOUCHPAD_PTP_MAX_CONTACTS 3

struct zmk_touchpad_ptp_contact {
    bool confidence; /* false = too large to be a finger (palm) */
    bool tip;        /* false = the contact leaves the surface in this frame */
    uint8_t id;      /* 0..2, constant while the contact lives */
    uint16_t x, y;   /* 0,0 = top left corner, in logical units of the descriptor */
};

struct zmk_touchpad_ptp_frame {
    uint16_t scan_time; /* 100 us units, relative */
    uint8_t count;      /* number of valid entries in contact[] */
    uint8_t buttons;    /* bit 0 = button 1 (under the surface), bit 1 = button 2 (left),
                           bit 2 = button 3 (right) */
    struct zmk_touchpad_ptp_contact contact[ZMK_TOUCHPAD_PTP_MAX_CONTACTS];
};

/* true while the host has switched the device to touchpad mode (input mode 3) */
bool zmk_touchpad_ptp_active(void);

/* send one frame (honours the host's "selective reporting" setting) */
int zmk_touchpad_ptp_send(const struct zmk_touchpad_ptp_frame *frame);

/* counters of the USB transport: frames sent, failed writes, waits for the endpoint that timed out,
 * motion frames dropped because the endpoint was busy, forced endpoint resets */
void zmk_touchpad_ptp_get_stats(uint32_t *sent, uint32_t *errors, uint32_t *wait_timeouts,
                                uint32_t *dropped, uint32_t *forced);

/* the report descriptor, for tests */
const uint8_t *zmk_touchpad_ptp_descriptor(unsigned int *size);
