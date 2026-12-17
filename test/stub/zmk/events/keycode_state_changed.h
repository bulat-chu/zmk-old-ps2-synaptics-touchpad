#pragma once
#include <zephyr/kernel.h>
#include <zmk/event_manager.h>
struct zmk_keycode_state_changed { uint16_t usage_page; uint32_t keycode; bool state; };
const struct zmk_keycode_state_changed *as_zmk_keycode_state_changed(const zmk_event_t *eh);
