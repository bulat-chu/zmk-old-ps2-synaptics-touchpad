#pragma once
#include <zmk/event_manager.h>
#include <zmk/usb.h>
#define ZMK_EVENT_DECLARE(x)
#define ZMK_SUBSCRIPTION_UNUSED
struct zmk_usb_conn_state_changed { enum zmk_usb_conn_state conn_state; };
const struct zmk_usb_conn_state_changed *as_zmk_usb_conn_state_changed(const zmk_event_t *eh);
