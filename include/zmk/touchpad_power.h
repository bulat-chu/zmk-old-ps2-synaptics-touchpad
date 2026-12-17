/*
 * Switching the Synaptics PS/2 touchpad on and off.
 *
 * Off means: no reporting, the pad sleeps (or is held in reset), the host is told that all fingers
 * are up. A touch can then neither move the cursor nor wake the host. The calls only record the wish
 * and return at once; the driver's receiving thread does the PS/2 work.
 *
 * SPDX-License-Identifier: MIT
 */

#pragma once

#include <stdbool.h>

/* switched on/off by the user (keys); it starts switched on */
void zmk_touchpad_set_enabled(bool on);
bool zmk_touchpad_is_enabled(void);
void zmk_touchpad_toggle(void);

/* the USB host sleeps: the pad is off meanwhile. Called by the driver itself when
 * CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_OFF_WHILE_HOST_ASLEEP is on (the default). */
void zmk_touchpad_set_host_asleep(bool asleep);
