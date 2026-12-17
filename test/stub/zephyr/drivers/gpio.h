#pragma once
#include <zephyr/device.h>
typedef uint32_t gpio_flags_t;
#define GPIO_OUTPUT_INACTIVE 1
struct gpio_dt_spec { const struct device *port; int pin; int dt_flags; };
int gpio_pin_configure_dt(const struct gpio_dt_spec *s, gpio_flags_t f);
int gpio_pin_set_dt(const struct gpio_dt_spec *s, int v);
#define GPIO_INPUT 1
#define GPIO_OUTPUT_LOW 4
int gpio_pin_get_raw(const struct device *, int); int gpio_pin_configure(const struct device *, int, uint32_t);
#define GPIO_PULL_UP 16
#define GPIO_PULL_DOWN 32
#define GPIO_OUTPUT_ACTIVE 8
static inline bool gpio_is_ready_dt(const struct gpio_dt_spec *s) { (void)s; return true; }
