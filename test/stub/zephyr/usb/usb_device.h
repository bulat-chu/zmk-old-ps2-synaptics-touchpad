#pragma once
#include <zephyr/kernel.h>
#include <zephyr/device.h>
enum usb_dc_status_code { USB_DC_ERROR, USB_DC_RESET, USB_DC_CONNECTED, USB_DC_CONFIGURED, USB_DC_DISCONNECTED, USB_DC_SUSPEND, USB_DC_RESUME, USB_DC_UNKNOWN };
int usb_wakeup_request(void);
struct usb_setup_packet { uint8_t bmRequestType, bRequest; uint16_t wValue, wIndex, wLength; };
