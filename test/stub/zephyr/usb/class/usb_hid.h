#pragma once
#include <zephyr/usb/usb_device.h>
struct hid_ops { int (*get_report)(const struct device *, struct usb_setup_packet *, int32_t *, uint8_t **); int (*set_report)(const struct device *, struct usb_setup_packet *, int32_t *, uint8_t **); void (*int_in_ready)(const struct device *); };
const struct device *device_get_binding(const char *);
void usb_hid_register_device(const struct device *, const uint8_t *, size_t, const struct hid_ops *);
int usb_hid_init(const struct device *);
int hid_int_ep_write(const struct device *, const uint8_t *, uint32_t, uint32_t *);
