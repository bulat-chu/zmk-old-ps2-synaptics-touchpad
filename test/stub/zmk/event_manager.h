#pragma once
typedef struct { int dummy; } zmk_event_t;
#define ZMK_EV_EVENT_BUBBLE 0
#define ZMK_LISTENER(mod, cb) static int (*const zmk_listener_##mod)(const zmk_event_t *) = cb;
#define ZMK_SUBSCRIPTION(mod, ev_type)
