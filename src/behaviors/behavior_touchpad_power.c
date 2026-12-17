/*
 * Behavior: switch the Synaptics PS/2 touchpad on / off.
 *
 *   tpad: touchpad_power { compatible = "zmk,behavior-touchpad-power"; #binding-cells = <1>; };
 *   ... &tpad TPAD_TOGGLE ...
 *
 * SPDX-License-Identifier: MIT
 */

#define DT_DRV_COMPAT zmk_behavior_touchpad_power

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/logging/log.h>
#include <drivers/behavior.h>

#include <dt-bindings/zmk/touchpad_power.h>
#include <zmk/behavior.h>
#include <zmk/touchpad_power.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#if DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT)

static int on_keymap_binding_pressed(struct zmk_behavior_binding *binding,
                                     struct zmk_behavior_binding_event event) {
    switch (binding->param1) {
    case TPAD_ON:
        zmk_touchpad_set_enabled(true);
        return ZMK_BEHAVIOR_OPAQUE;
    case TPAD_OFF:
        zmk_touchpad_set_enabled(false);
        return ZMK_BEHAVIOR_OPAQUE;
    case TPAD_TOGGLE:
        zmk_touchpad_toggle();
        return ZMK_BEHAVIOR_OPAQUE;
    default:
        LOG_ERR("Unknown touchpad power command: %d", binding->param1);
        return -ENOTSUP;
    }
}

static int on_keymap_binding_released(struct zmk_behavior_binding *binding,
                                      struct zmk_behavior_binding_event event) {
    return ZMK_BEHAVIOR_OPAQUE;
}

static const struct behavior_driver_api behavior_touchpad_power_driver_api = {
    .binding_pressed = on_keymap_binding_pressed,
    .binding_released = on_keymap_binding_released,
};

BEHAVIOR_DT_INST_DEFINE(0, NULL, NULL, NULL, NULL, POST_KERNEL,
                        CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &behavior_touchpad_power_driver_api);

#endif /* DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT) */
