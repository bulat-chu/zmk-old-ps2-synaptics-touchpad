#pragma once
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#define INPUT_REL_X 0
#define INPUT_REL_Y 1
#define INPUT_REL_WHEEL 8
#define INPUT_REL_HWHEEL 6
#define INPUT_BTN_0 0x100
#define INPUT_BTN_1 0x101
#define INPUT_BTN_2 0x102
int input_report_rel(const struct device *dev, uint16_t code, int32_t v, bool sync, int to);
int input_report_key(const struct device *dev, uint16_t code, int32_t v, bool sync, int to);
