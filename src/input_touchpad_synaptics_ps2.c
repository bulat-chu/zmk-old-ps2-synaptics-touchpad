/*
 * Synaptics PS/2 touchpad (developed on the ThinkPad X201 pad): mouse mode with the gestures made
 * here, and Windows Precision Touchpad mode (src/touchpad_ptp.c) where the host makes them.
 *
 * What the tests on this pad showed (see docs/PROTOCOL.md):
 *   - Absolute mode 0xC5 (hardware gestures off) + advanced gesture mode makes the pad send two
 *     packets in turn, about 41 times per second each:
 *       slot 1: a NEWABS packet (x, y, z, w)           first finger that touched the pad
 *       slot 2: an advanced-gesture packet (w == 2)    second finger that touched the pad
 *   - The fingers keep their slots in the order they landed. If the first finger leaves, the
 *     second one becomes slot 1. A third finger is not reported (only w == 1 says "3 or more")
 *     until one of the first two leaves.
 *   - w in the slot-1 packet: 0 = two fingers, 1 = three or more, 4..7 = one finger, others = wide
 *     contact. z == 0 or x == y == 1 means "no finger".
 *
 * The driver talks PS/2 itself (PIO or polled, see "PS/2 transfers"), resets the pad, queries it,
 * switches the mode, then reads bytes in its own thread, cuts them into 6-byte packets with a
 * sliding re-sync and hands them to a second thread that decodes them.
 */

#define DT_DRV_COMPAT zmk_input_touchpad_synaptics_ps2

#ifdef TPAD_HOST_TEST
#define TPAD_USE_PIO 0
#else
#include <zephyr/devicetree.h>
/* PIO receive when the touchpad node names a PIO block: pio = <&pio0>; */
#define TPAD_USE_PIO DT_INST_NODE_HAS_PROP(0, pio)
#endif

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/input/input.h>

#if IS_ENABLED(CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_PTP)
#include <zmk/touchpad_ptp.h>
#define TPAD_PTP_MATCH_MAX CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_PTP_MATCH_MAX
#define TPAD_PTP_LIFT_GRACE CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_PTP_LIFT_GRACE_FRAMES
#define TPAD_PTP_F2_STALE_MS CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_PTP_F2_STALE_MS
#define TPAD_PTP_THIRD IS_ENABLED(CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_PTP_THIRD_FINGER)
#endif
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zmk/touchpad_power.h>

#if TPAD_USE_PIO
#include <zephyr/drivers/misc/pio_rpi_pico/pio_rpi_pico.h>
#include <hardware/pio.h>
#endif

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#define TPAD_THREAD_STACK_SIZE 2048
#define TPAD_INIT_ATTEMPTS 3
#define TPAD_START_RETRY_MAX_MS 10000 /* pause between start attempts grows up to this */
#define TPAD_PKT_QUEUE_LEN 64
#define TPAD_AGM_STALE_MS 60 /* slot-2 data older than this is ignored */
/* touch hysteresis (same idea as the Linux driver: down above ON, up only below OFF) */
#define TPAD_Z_ON CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_Z_ON
#define TPAD_Z_OFF CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_Z_OFF
#define TPAD_LOG_INTERVAL_MS CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_LOG_INTERVAL_MS
/* motion suppression (what the vendor driver calls finger-down / finger-count-change / hook-back
 * suppression and jump filtering) */
#define TPAD_SUP_DOWN CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_SUPPRESS_DOWN_PACKETS
#define TPAD_SUP_COUNT CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_SUPPRESS_COUNT_CHANGE_PACKETS
#define TPAD_HOOKBACK_Z CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_HOOKBACK_Z
#define TPAD_MAX_JUMP CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_MAX_JUMP
#define TPAD_THIRD_ON CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_THIRD_FINGER_ON_PACKETS
#define TPAD_THIRD_OFF CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_THIRD_FINGER_OFF_PACKETS
#define TPAD_RECOVERY IS_ENABLED(CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_RECOVERY)
#define TPAD_STALL_MS CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_RECOVERY_STALL_MS
#define TPAD_REINIT_MIN_MS 1000 /* the pad is restarted at most this often */
#define TPAD_PTP_TYPING_GUARD IS_ENABLED(CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_PTP_TYPING_GUARD)
#define TPAD_LAND_Z_RISE CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_LAND_Z_RISE
#define TPAD_LAND_MAX CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_LAND_MAX_PACKETS
#define TPAD_LIFT_DELAY CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_LIFT_DELAY_PACKETS
#define TPAD_SPEED_PERCENT CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_SPEED_PERCENT
#define TPAD_SLEEP_WHEN_OFF IS_ENABLED(CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_SLEEP_WHEN_OFF)
#define TPAD_OFF_HOLDS_RESET IS_ENABLED(CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_OFF_HOLDS_RESET)

/* tap, drag, palm and typing protection */
#define TPAD_TAP_MAX_MS CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_TAP_MAX_MS
#define TPAD_TAP_MOVE CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_TAP_MOVE
#define TPAD_DRAG_WINDOW_MS CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_DRAG_WINDOW_MS
#define TPAD_TYPING_GUARD_MS CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_TYPING_GUARD_MS
#define TPAD_PALM_PACKETS CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_PALM_PACKETS
#define TPAD_CLICK_MS 15 /* time between button down and button up of a tap click */

/* two-finger scroll */
#define TPAD_SCROLL_NATURAL IS_ENABLED(CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_NATURAL_SCROLL)
#define TPAD_SCROLL_AXIS_LOCK IS_ENABLED(CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_SCROLL_AXIS_LOCK)
#define TPAD_SCROLL_MM10 CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_SCROLL_MM_PER_NOTCH_X10
#define TPAD_SCROLL_DECIDE_MM10 25 /* the scroll axis is chosen after the fingers travelled 2.5 mm */

/* bits of the pad's "capabilities" word that matter for the buttons */
#define TPAD_CAP_MIDDLE_BTN BIT(18)

#define TPAD_BTN_LEFT BIT(0)
#define TPAD_BTN_RIGHT BIT(1)
#define TPAD_BTN_MIDDLE BIT(2)

#define TPAD_MODE_ABS_HIGHRATE_W_NOGESTURE 0xC5
#define TPAD_MODE_SLEEP 0x08 /* mode byte bit 3: the pad stops scanning (capabilities bit 4) */
#define TPAD_CAP_SLEEP BIT(4)
#define TPAD_SAMPLE_RATE_AFTER_MODE 0x14
#define TPAD_SAMPLE_RATE_AGM 0xC8

#define PS2_ACK 0xFA
#define PS2_RESEND 0xFE
#define EDGE_TIMEOUT_US 400

struct tpad_config {
    struct gpio_dt_spec clk;
    struct gpio_dt_spec data;
    struct gpio_dt_spec rst;
    int x_min, x_max, y_min, y_max; /* active area in pad units (devicetree, Kconfig is the default) */
#if TPAD_USE_PIO
    const struct device *pio_dev;
    uint8_t clk_gpio, data_gpio; /* GPIO numbers as the PIO sees them (0..47) */
#endif
};

struct tpad_pkt {
    uint8_t b[6];
    uint32_t ms;
    bool gap;     /* packets before this one were lost */
    bool aborted; /* made up by the driver (off, restart): the touch ends, but it is no tap */
};

struct tpad_finger {
    int x, y, z;
    uint32_t ms;
    bool seen;
};

struct tpad_data {
    const struct device *dev;
    const struct tpad_config *cfg;
    bool ptp_owner; /* this pad feeds the (single) PTP USB interface */

    K_KERNEL_STACK_MEMBER(rx_stack, TPAD_THREAD_STACK_SIZE);
    struct k_thread rx_thread;
    K_KERNEL_STACK_MEMBER(proc_stack, TPAD_THREAD_STACK_SIZE);
    struct k_thread proc_thread;

    /* used by the receiving thread */
    uint8_t win[6];
    int win_n;
    struct k_msgq pkt_q;
    char pkt_q_buf[TPAD_PKT_QUEUE_LEN * sizeof(struct tpad_pkt)];
    uint32_t dropped, bad_sync, skipped;

    bool has_middle; /* set by the init code, read by the processing thread */
    bool has_agm;    /* advanced gesture mode: the pad reports a second finger */
    bool has_sleep;  /* the pad has a sleep mode (used while it is switched off) */
    bool is_off;     /* switched off (by a key or because the host sleeps); receiving thread only */

    /* used by the processing thread */
    struct tpad_finger f1, f2;
    bool touch1, touch2; /* finger 1 / finger 2 count as touching (with hysteresis) */

    /* cursor motion with suppression (finger 1 only) */
    int prev_n, sup_left, prev_z, jump_cnt;
    int sup_reason; /* 1 = finger down, 2 = finger count changed */
    bool have_last;
    int last_x, last_y;
    int acc_dx, acc_dy; /* cursor motion sent since the last log line */
    int rem_x, rem_y; /* fractions of a cursor step left over by the speed scaling */

    /* tap, drag, palm, typing (processing thread; last_key_ms is written by the ZMK listener) */
    enum { TAP_IDLE, TAP_TOUCH, TAP_WAIT, TAP_DRAG } tap_state;
    bool was_down, tap_ok, palm, block, ignore_typing;
    int touch_pkts, wide_cnt, start_x, start_y;
    uint32_t touch_ms, lift_ms;
    atomic_t last_key_ms; /* uint32 ms, written by the ZMK listener thread */
    atomic_t have_key;

    /* Windows Precision Touchpad mode: tracked contacts 0 and 1 are real fingers, 2 is the third
     * finger that the pad only counts (its position is made up) */
    struct {
        bool active, lift;
        int x, y;
        int miss; /* frames in a row in which the pad did not show this finger although it should */
    } pc[3];
    uint8_t pbuttons; /* button bits of the last frame */
    uint8_t mouse_btn_down; /* mouse buttons held in mouse mode (bit 0 left, 1 right, 2 middle) */
    bool ptp_prev, ptp_running;
    uint32_t ptp_t0, ptp_log_ms;
    int ptp_log_count;

    /* recovery (written by the receiving thread) */
    atomic_t last_pkt_ms, last_reinit_ms; /* uint32 ms */
    atomic_t rx_touching; /* the last first-finger packet had a finger on the pad */
    atomic_t reinit_req;  /* the pad announced a reset: self-test result 0xAA 0x00 */
    bool gap;             /* receiving thread: a packet was lost, the next one carries the mark */
    bool running;         /* the pad has been started and is sending (receiving thread only) */
    bool identified;      /* the full start-up has succeeded once: capabilities known */
    uint32_t q_max;       /* the fullest the packet queue has been */
    uint8_t skip_prev;
    uint32_t reinits;

    /* a click button is released from a work item, not by sleeping in the processing thread */
    struct k_work_delayable click_work;
    uint16_t click_btn;
    bool click_pending, click_work_ready;

    /* debounce of the finger count between two and three */
    int n_stable, n_cand, n_cnt;
    int n_pub; /* the finger count of the last slot-1 packet (after the debounce) */
    uint32_t stat_f2_miss; /* frames in which the pad said two fingers but gave no second position */

    /* two fingers: scroll and right click */
    bool multi_seen; /* two or more fingers were on the pad during this touch */
    bool tap2_ok, scrolled, sc_have;
    int max_n, sc_axis; /* sc_axis: 0 = undecided, 1 = vertical, 2 = horizontal, 3 = both */
    int sc_x, sc_y, sc_sup, sc_acc_x, sc_acc_y, sc_tot_x, sc_tot_y;
    int x_res, y_res; /* pad resolution, units per mm (for equal speed on both axes) */
    uint32_t stat_down, stat_count, stat_hook, stat_jump, stat_land, stat_lift;
    int mvq_x[4], mvq_y[4], mvq_n; /* cursor steps held back until the finger is known to stay */
    uint8_t buttons;
    int w;
    int last_n;
    uint32_t last_log_ms;
};

/* the longest lock by the transport, in microseconds (interrupts; with PIO: other threads) */
static volatile uint32_t tpad_max_lock_us;

#ifdef TPAD_HOST_TEST
static const struct tpad_config tpad_test_config = {
    .x_min = CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_X_MIN,
    .x_max = CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_X_MAX,
    .y_min = CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_Y_MIN,
    .y_max = CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_Y_MAX,
};
static struct tpad_data tpad_data = {.cfg = &tpad_test_config, .ptp_owner = true};
#else
static struct tpad_data tpad_data;
#endif

/* mouse events are only sent in mouse mode; in Windows Precision Touchpad mode the host does it all */
static inline bool tpad_ptp_active(const struct tpad_data *d) {
#if IS_ENABLED(CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_PTP)
    return d->ptp_owner && zmk_touchpad_ptp_active();
#else
    ARG_UNUSED(d);
    return false;
#endif
}

static inline bool tpad_mouse_mode(const struct tpad_data *d) { return !tpad_ptp_active(d); }

/* The button state is changed by the processing thread and by the click-release work item (system
 * work queue): both take this (recursive) mutex. */
static K_MUTEX_DEFINE(tpad_btn_lock);

static void tpad_key(struct tpad_data *d, uint16_t code, int value) {
    if (tpad_mouse_mode(d)) {
        const uint8_t bit = code == INPUT_BTN_0 ? 1 : (code == INPUT_BTN_1 ? 2 : 4);

        k_mutex_lock(&tpad_btn_lock, K_FOREVER);
        if (value) {
            d->mouse_btn_down |= bit;
        } else {
            d->mouse_btn_down &= ~bit;
        }
        k_mutex_unlock(&tpad_btn_lock);
        input_report_key(d->dev, code, value, true, K_FOREVER);
    }
}

static void tpad_rel(struct tpad_data *d, uint16_t code, int value, bool sync) {
    if (tpad_mouse_mode(d)) {
        input_report_rel(d->dev, code, value, sync, K_NO_WAIT);
    }
}

/* ---------------------------------------------------------------- PS/2 transfers */

/*
 * Receiving (device -> host) works in one of two ways:
 *
 *   PIO (RP2040 / RP2350, devicetree property "pio"): a PIO state machine samples DATA at every
 *     falling edge of CLK and pushes the 11 bits of a frame (start, 8 data, parity, stop) into its
 *     FIFO. The CPU only collects whole bytes: no interrupts are locked, the receiving thread sleeps
 *     between bytes, and other drivers (the TrackPoint's interrupt-driven PS/2 host, USB) are not
 *     disturbed. The pins stay ordinary GPIOs: the state machine only reads them.
 *
 *   polled (any other chip): the CPU waits for the clock edges itself, with interrupts locked for
 *     the length of one byte (about 1 ms). It was the first implementation: an interrupt-driven
 *     PS/2 host sampled the bits too late on this pad (the ACK 0xFA was read as 0xF6). It costs idle
 *     time and delays every other interrupt by up to a byte time.
 *
 * Sending (host -> device) is done by the CPU in both cases. It is only needed for commands: at
 * start-up, after a restart and when the pad is switched on or off. With PIO it holds off only the
 * other threads, not interrupts (see TP_WRITE_LOCK).
 */

#ifdef TPAD_HOST_TEST

int tp_read(const struct tpad_data *d, uint8_t *out, uint32_t timeout_ms);
int tp_write(const struct tpad_data *d, uint8_t byte);
static inline void tpad_rx_stop(const struct tpad_data *d) { ARG_UNUSED(d); }

#else /* real hardware */

#define CLK(d) (&(d)->cfg->clk)
#define DATA(d) (&(d)->cfg->data)

static inline int rd(const struct gpio_dt_spec *s) { return gpio_pin_get_raw(s->port, s->pin); }
/* released = input; a pull-up/-down from the devicetree flags is kept (the pad has its own pull-ups,
 * add GPIO_PULL_UP only if the lines float without the pad) */
static inline void pin_release(const struct gpio_dt_spec *s) {
    gpio_pin_configure(s->port, s->pin,
                       GPIO_INPUT | (s->dt_flags & (GPIO_PULL_UP | GPIO_PULL_DOWN)));
}
static inline void pin_low(const struct gpio_dt_spec *s) {
    gpio_pin_configure(s->port, s->pin, GPIO_OUTPUT_LOW);
}

static inline void tpad_note_lock(uint32_t t0) {
    const uint32_t us = k_cyc_to_us_floor32(k_cycle_get_32() - t0);

    if (us > tpad_max_lock_us) {
        tpad_max_lock_us = us;
    }
}

/* wait until CLK has the given level; returns 0, or -ETIMEDOUT */
static int wait_clk(const struct tpad_data *d, int level, uint32_t timeout_us) {
    const uint32_t start = k_cycle_get_32();

    while (rd(CLK(d)) != level) {
        if (k_cyc_to_us_floor32(k_cycle_get_32() - start) > timeout_us) {
            return -ETIMEDOUT;
        }
    }
    return 0;
}

#if TPAD_USE_PIO

/*
 * The receive program. The pins are only known at run time, so it is assembled here:
 *
 *   0: wait 0 pin CLK-DATA [2] ; falling edge; DATA is sampled ~1.5 us later (stable while CLK is low)
 *   1: in   pins, 1            ; DATA (in_base = DATA)
 *   2: wait 1 pin CLK-DATA     ; rising edge   (wrap 2 -> 0)
 *
 * CLK is addressed relative to the IN pins ("wait pin"), not as "wait gpio": the SDK maps the IN
 * base for a GPIO base of 16 (GPIO32..47 on the RP2350B), but only newer SDKs also correct the
 * index of "wait gpio" when the program is loaded. With "wait pin" both SDK versions are right.
 *
 * Autopush after 11 bits, shifting right: a frame ends up in bits 21..31 of the FIFO word.
 * The state machine runs at about 2 MHz, so spikes on CLK shorter than ~0.5 us are not seen.
 */
#define TPAD_PIO_SM_HZ 2000000U
#define TPAD_PIO_IDLE_US 150U    /* CLK high this long = between two frames */
#define TPAD_PIO_IDLE_MAX_US 5000U

static struct {
    PIO pio;
    uint sm;
    uint offset;
    uint16_t insn[3];
    struct pio_program program;
    bool ready;
    uint32_t restarts; /* the state machine was put back in step (framing error, overflow) */
} tpad_pio;

static void tpad_pio_start(void) {
    pio_sm_set_enabled(tpad_pio.pio, tpad_pio.sm, false);
    pio_sm_clear_fifos(tpad_pio.pio, tpad_pio.sm);
    pio_sm_restart(tpad_pio.pio, tpad_pio.sm);
    pio_sm_exec(tpad_pio.pio, tpad_pio.sm, pio_encode_jmp(tpad_pio.offset));
    tpad_pio.pio->fdebug = 1u << (PIO_FDEBUG_RXSTALL_LSB + tpad_pio.sm); /* write 1 to clear */
    pio_sm_set_enabled(tpad_pio.pio, tpad_pio.sm, true);
}

static void tpad_pio_stop(void) { pio_sm_set_enabled(tpad_pio.pio, tpad_pio.sm, false); }

/* Put the state machine back in step: wait for a pause between frames, then start it again. */
static void tpad_pio_resync(const struct tpad_data *d) {
    const uint32_t t0 = k_cycle_get_32();
    uint32_t high_since = t0;

    tpad_pio_stop();
    tpad_pio.restarts++;
    while (k_cyc_to_us_floor32(k_cycle_get_32() - t0) < TPAD_PIO_IDLE_MAX_US) {
        const uint32_t now = k_cycle_get_32();

        if (rd(CLK(d)) == 0) {
            high_since = now;
        } else if (k_cyc_to_us_floor32(now - high_since) >= TPAD_PIO_IDLE_US) {
            break;
        }
    }
    tpad_pio_start();
}

static int tpad_pio_setup(const struct tpad_data *d) {
    const struct tpad_config *cfg = d->cfg;
    const uint clk = cfg->clk_gpio;
    const uint data = cfg->data_gpio;
    size_t sm;

    if (!device_is_ready(cfg->pio_dev)) {
        LOG_ERR("TPAD: PIO block not ready (set status = \"okay\" on the PIO node)");
        return -ENODEV;
    }
    tpad_pio.pio = pio_rpi_pico_get_pio(cfg->pio_dev);

    /* A PIO block sees 32 GPIOs: 0..31, or 16..47 on the RP2350 (gpio base 16). */
    if (clk >= 32 || data >= 32) {
#if defined(PICO_PIO_VERSION) && PICO_PIO_VERSION > 0
        if (clk < 16 || data < 16 || pio_set_gpio_base(tpad_pio.pio, 16) != 0) {
            LOG_ERR("TPAD: CLK (GPIO%u) and DATA (GPIO%u) must both be in 0..31 or in 16..47",
                    clk, data);
            return -EINVAL;
        }
#else
        LOG_ERR("TPAD: GPIO%u / GPIO%u cannot be used by this PIO", clk, data);
        return -EINVAL;
#endif
    }

    const uint clk_idx = (clk - data) & 31; /* CLK as seen from the IN pins (base = DATA) */

    tpad_pio.insn[0] = pio_encode_wait_pin(false, clk_idx) | pio_encode_delay(2);
    tpad_pio.insn[1] = pio_encode_in(pio_pins, 1);
    tpad_pio.insn[2] = pio_encode_wait_pin(true, clk_idx);
    tpad_pio.program = (struct pio_program){
        .instructions = tpad_pio.insn,
        .length = ARRAY_SIZE(tpad_pio.insn),
        .origin = -1,
    };
    if (!pio_can_add_program(tpad_pio.pio, &tpad_pio.program)) {
        LOG_ERR("TPAD: no room for the PS/2 program in the PIO block");
        return -ENOMEM;
    }
    if (pio_rpi_pico_allocate_sm(cfg->pio_dev, &sm) != 0) {
        LOG_ERR("TPAD: no free state machine in the PIO block");
        return -EBUSY;
    }
    tpad_pio.sm = sm;
    tpad_pio.offset = pio_add_program(tpad_pio.pio, &tpad_pio.program);

    pio_sm_config c = pio_get_default_sm_config();

    sm_config_set_wrap(&c, tpad_pio.offset, tpad_pio.offset + 2);
    sm_config_set_in_pins(&c, data);
    sm_config_set_in_shift(&c, true, true, 11);
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_RX); /* 8 frames of room */
    sm_config_set_clkdiv(&c, (float)sys_clock_hw_cycles_per_sec() / TPAD_PIO_SM_HZ);
    pio_sm_init(tpad_pio.pio, tpad_pio.sm, tpad_pio.offset, &c); /* leaves it disabled */
    tpad_pio.ready = true;
    LOG_INF("TPAD: PS/2 receive on PIO state machine %u (CLK GPIO%u, DATA GPIO%u)", tpad_pio.sm,
            clk, data);
    return 0;
}

static inline void tpad_rx_stop(const struct tpad_data *d) {
    ARG_UNUSED(d);
    tpad_pio_stop();
}
static inline void tpad_rx_start(const struct tpad_data *d) {
    ARG_UNUSED(d);
    tpad_pio_start();
}

/* device -> host byte from the state machine. Sleeps (1 ms steps) up to timeout_ms for it. */
static int tp_read(const struct tpad_data *d, uint8_t *out, uint32_t timeout_ms) {
    const uint32_t start = k_uptime_get_32();

    while (pio_sm_is_rx_fifo_empty(tpad_pio.pio, tpad_pio.sm)) {
        if (tpad_pio.pio->fdebug & (1u << (PIO_FDEBUG_RXSTALL_LSB + tpad_pio.sm))) {
            /* the FIFO was full: frames were lost and the state machine is out of step */
            tpad_pio_resync(d);
            return -EOVERFLOW;
        }
        if ((k_uptime_get_32() - start) >= timeout_ms) {
            return -ETIMEDOUT;
        }
        k_msleep(1);
    }

    const uint32_t f = pio_sm_get(tpad_pio.pio, tpad_pio.sm) >> 21; /* bit 0 = start bit */

    *out = (uint8_t)(f >> 1);
    if ((f & 0x001) != 0 || (f & 0x400) == 0) {
        tpad_pio_resync(d); /* no start or stop bit: the frame boundaries are lost */
        return -EIO;
    }
    if ((__builtin_popcount((f >> 1) & 0x1ff) & 1) == 0) { /* odd parity over data + parity */
        return -EBADMSG;
    }
    return 0;
}

#else /* polled receive */

static inline void tpad_rx_stop(const struct tpad_data *d) { ARG_UNUSED(d); }
static inline void tpad_rx_start(const struct tpad_data *d) { ARG_UNUSED(d); }

/* device -> host byte. Waits (busy) up to timeout_ms for the start bit. */
static int tp_read(const struct tpad_data *d, uint8_t *out, uint32_t timeout_ms) {
    if (wait_clk(d, 0, timeout_ms * 1000U)) {
        return -ETIMEDOUT;
    }

    unsigned int key = irq_lock();
    const uint32_t lock_t0 = k_cycle_get_32();
    int ret = 0;
    uint8_t value = 0;
    int ones = 0;

    /* start bit is already on DATA at the first falling edge */
    if (rd(DATA(d)) != 0) {
        ret = -EIO;
        goto out;
    }
    for (int i = 0; i < 8; i++) {
        if (wait_clk(d, 1, EDGE_TIMEOUT_US) || wait_clk(d, 0, EDGE_TIMEOUT_US)) {
            ret = -ETIMEDOUT;
            goto out;
        }
        int bit = rd(DATA(d));
        value |= (uint8_t)(bit << i);
        ones += bit;
    }
    /* parity bit */
    if (wait_clk(d, 1, EDGE_TIMEOUT_US) || wait_clk(d, 0, EDGE_TIMEOUT_US)) {
        ret = -ETIMEDOUT;
        goto out;
    }
    ones += rd(DATA(d));
    /* stop bit */
    if (wait_clk(d, 1, EDGE_TIMEOUT_US) || wait_clk(d, 0, EDGE_TIMEOUT_US)) {
        ret = -ETIMEDOUT;
        goto out;
    }
    if (rd(DATA(d)) != 1) {
        ret = -EIO;
    }
    if (wait_clk(d, 1, EDGE_TIMEOUT_US) && ret == 0) {
        ret = -ETIMEDOUT; /* the clock never came back up: the bus is stuck */
    }

    if ((ones & 1) == 0 && ret == 0) { /* odd parity expected over data + parity */
        ret = -EBADMSG;
    }
    *out = value;

out:
    tpad_note_lock(lock_t0);
    irq_unlock(key);
    return ret;
}

#endif /* TPAD_USE_PIO */

/*
 * What tp_write holds off while it follows the device's clock. With the PIO receiver the CPU waits
 * for the clock edges only while sending (a command now and then). There only the other threads are
 * held off (scheduler lock): interrupts stay on, so a second PS/2 device that is read bit by bit in
 * its interrupt (the TrackPoint, ps2_gpio) does not lose bits while the pad is (re)started. An
 * interrupt delays the write by a few microseconds; the pad accepts the data bit anywhere in the
 * ~40 us low half of its clock. The polled build keeps interrupts locked (its reads need that too).
 */
#if TPAD_USE_PIO
#define TP_WRITE_LOCK() (k_sched_lock(), 0U)
#define TP_WRITE_UNLOCK(key) ((void)(key), k_sched_unlock())
#else
#define TP_WRITE_LOCK() irq_lock()
#define TP_WRITE_UNLOCK(key) irq_unlock(key)
#endif

/* host -> device byte (request-to-send, then the device clocks the byte in) */
static int tp_write(const struct tpad_data *d, uint8_t byte) {
    /* The receiver must not take the device's clock pulses for a frame. */
    tpad_rx_stop(d);

    /* Locked (TP_WRITE_LOCK) only for the short request-to-send, and again from the first device
     * clock on. The wait for that first clock (up to 15 ms) runs unlocked. */
    unsigned int key = TP_WRITE_LOCK();
    uint32_t lock_t0 = k_cycle_get_32();
    bool locked = true;
    int ret = 0;
    int ones = 0;

    pin_release(DATA(d));
    pin_release(CLK(d));
    k_busy_wait(50);

    pin_low(CLK(d)); /* inhibit communication for >= 100 us */
    k_busy_wait(150);
    pin_low(DATA(d)); /* start bit */
    k_busy_wait(10);
    pin_release(CLK(d)); /* the device now starts clocking */
    tpad_note_lock(lock_t0);
    TP_WRITE_UNLOCK(key);
    locked = false;

    for (int i = 0; i < 8; i++) {
        if (wait_clk(d, 0, i == 0 ? 15000U : EDGE_TIMEOUT_US)) {
            ret = -ETIMEDOUT;
            goto out;
        }
        if (i == 0) {
            key = TP_WRITE_LOCK();
            lock_t0 = k_cycle_get_32(); /* the first clock is here: the rest must not be interrupted */
            locked = true;
        }
        int bit = (byte >> i) & 1;
        ones += bit;
        if (bit) {
            pin_release(DATA(d));
        } else {
            pin_low(DATA(d));
        }
        if (wait_clk(d, 1, EDGE_TIMEOUT_US)) {
            ret = -ETIMEDOUT;
            goto out;
        }
    }
    /* parity bit (odd parity) */
    if (wait_clk(d, 0, EDGE_TIMEOUT_US)) {
        ret = -ETIMEDOUT;
        goto out;
    }
    if ((ones & 1) == 0) {
        pin_release(DATA(d));
    } else {
        pin_low(DATA(d));
    }
    if (wait_clk(d, 1, EDGE_TIMEOUT_US)) {
        ret = -ETIMEDOUT;
        goto out;
    }
    /* stop bit: release DATA */
    if (wait_clk(d, 0, EDGE_TIMEOUT_US)) {
        ret = -ETIMEDOUT;
        goto out;
    }
    pin_release(DATA(d));
    if (wait_clk(d, 1, EDGE_TIMEOUT_US)) {
        ret = -ETIMEDOUT;
        goto out;
    }
    /* acknowledge: the device pulls DATA low for one clock */
    if (wait_clk(d, 0, EDGE_TIMEOUT_US)) {
        ret = -ETIMEDOUT;
        goto out;
    }
    if (rd(DATA(d)) != 0) {
        ret = -EIO;
    }
    if (wait_clk(d, 1, EDGE_TIMEOUT_US) && ret == 0) {
        ret = -ETIMEDOUT;
    }

out:
    pin_release(DATA(d));
    pin_release(CLK(d));
    if (locked) {
        tpad_note_lock(lock_t0);
        TP_WRITE_UNLOCK(key);
    }
    tpad_rx_start(d); /* ready for the answer, which starts a while after the ACK bit */
    return ret;
}

#endif /* TPAD_HOST_TEST */

/* throw away whatever the pad still wants to send (stops when it is quiet for 20 ms) */
static void tp_drain(const struct tpad_data *d) {
    uint8_t b;

    for (int i = 0; i < 64; i++) {
        if (tp_read(d, &b, 20) == -ETIMEDOUT) {
            break;
        }
    }
}

/* ONE try: send a command, expect an ACK, then read resp_len more bytes. No resend inside. */
static int cmd_once(const struct tpad_data *d, uint8_t c, uint8_t *resp, int resp_len) {
    uint8_t b = 0;
    int err = tp_write(d, c);

    if (err) {
        LOG_WRN("TPAD: write 0x%02x failed: %d", c, err);
        return err;
    }
    err = tp_read(d, &b, 100);
    if (err) {
        LOG_WRN("TPAD: no ACK for 0x%02x: %d", c, err);
        return err;
    }
    if (b == PS2_RESEND) {
        return -EAGAIN;
    }
    if (b != PS2_ACK) {
        LOG_WRN("TPAD: 0x%02x answered 0x%02x instead of ACK", c, b);
        return -EPROTO;
    }
    for (int i = 0; i < resp_len; i++) {
        err = tp_read(d, &resp[i], 100);
        if (err) {
            LOG_WRN("TPAD: response byte %d of 0x%02x failed: %d", i, c, err);
            return err;
        }
    }
    return 0;
}

/* ------------------------------------------------------------------ receiving */

/* Feed one received byte: cut the stream into 6-byte packets with a sliding re-sync. */
static void tpad_rx_byte(struct tpad_data *d, uint8_t byte) {
    uint8_t *p = d->win;

    if (d->win_n == 0 && (byte & 0xC8) != 0x80) {
        d->skipped++; /* not the start of a packet */
        if (d->skip_prev == 0xAA && byte == 0x00) {
            atomic_set(&d->reinit_req, 1); /* the pad's reset answer: it has forgotten its mode */
        }
        d->skip_prev = byte;
        return;
    }
    d->skip_prev = 0;
    p[d->win_n++] = byte;
    if (d->win_n < 6) {
        return;
    }
    if ((p[3] & 0xC8) == 0xC0) {
        struct tpad_pkt pkt;

        memcpy(pkt.b, p, 6);
        pkt.ms = k_uptime_get_32();
        pkt.gap = d->gap;
        atomic_set(&d->last_pkt_ms, (atomic_val_t)pkt.ms);
        if ((((p[0] & 0x30) >> 2) | ((p[0] & 0x04) >> 1) | ((p[3] & 0x04) >> 2)) != 2) {
            atomic_set(&d->rx_touching, p[2] > 0); /* a first-finger packet: is a finger on the pad? */
        }
        if (k_msgq_put(&d->pkt_q, &pkt, K_NO_WAIT) != 0) {
            d->dropped++;
            d->gap = true; /* the next queued packet tells the processing thread about the hole */
        } else {
            const uint32_t used = k_msgq_num_used_get(&d->pkt_q);

            d->gap = false;
            if (used > d->q_max) {
                d->q_max = used;
            }
        }
        d->win_n = 0;
    } else {
        /* false start: slide by one byte (do not throw the whole packet away) */
        d->bad_sync++;
        memmove(p, p + 1, 5);
        d->win_n = 5;
        while (d->win_n > 0 && (p[0] & 0xC8) != 0x80) {
            memmove(p, p + 1, d->win_n - 1);
            d->win_n--;
            d->skipped++;
        }
    }
}

/* ------------------------------------------------------------------- decoding */

/* position inside the touch area, 0..100 % (clamped) */
static int tpad_pct(int v, int lo, int hi) {
    if (v <= lo) {
        return 0;
    }
    if (v >= hi) {
        return 100;
    }
    return (v - lo) * 100 / (hi - lo);
}

/* delta * num / den, keeping the remainder so that slow moves are not lost */
static int tpad_scale(int delta, int num, int den, int *rem) {
    const int v = delta * num + *rem;
    const int out = v / den;

    *rem = v - out * den;
    return out;
}

/* really hand a cursor step to the input subsystem */
static void tpad_emit(struct tpad_data *d, int ox, int oy) {
    if (ox == 0 && oy == 0) {
        return;
    }
    if (ox != 0) {
        tpad_rel(d, INPUT_REL_X, ox, oy == 0);
    }
    if (oy != 0) {
        tpad_rel(d, INPUT_REL_Y, oy, true);
    }
    d->acc_dx += ox;
    d->acc_dy += oy;
}

/*
 * finger move in pad units -> cursor move. Pad y grows upwards, the HID y axis grows downwards.
 * The steps go through a short queue (LIFT_DELAY packets): when the finger is lifted the queued
 * steps are thrown away, because the position shifts while the finger rolls off the pad.
 */
static void tpad_send_motion(struct tpad_data *d, int dx, int dy) {
    const int xr = d->x_res > 0 ? d->x_res : 1;
    const int yr = d->y_res > 0 ? d->y_res : 1;
    /* the same cursor speed per mm of finger travel on both axes */
    const int ox = tpad_scale(dx, TPAD_SPEED_PERCENT, 100, &d->rem_x);
    const int oy = -tpad_scale(dy, TPAD_SPEED_PERCENT * xr, 100 * yr, &d->rem_y);

    if (TPAD_LIFT_DELAY <= 0) {
        tpad_emit(d, ox, oy);
        return;
    }
    if (d->mvq_n >= TPAD_LIFT_DELAY) {
        tpad_emit(d, d->mvq_x[0], d->mvq_y[0]);
        for (int i = 1; i < d->mvq_n; i++) {
            d->mvq_x[i - 1] = d->mvq_x[i];
            d->mvq_y[i - 1] = d->mvq_y[i];
        }
        d->mvq_n--;
    }
    d->mvq_x[d->mvq_n] = ox;
    d->mvq_y[d->mvq_n] = oy;
    d->mvq_n++;
}

/* the touch is over (or the finger count changed): the held-back steps were the lift-off drift */
static void tpad_drop_queue(struct tpad_data *d) {
    if (d->mvq_n > 0) {
        d->stat_lift += d->mvq_n;
        d->mvq_n = 0;
    }
}

/* a key was pressed (called from the ZMK listener): touches during the next moments are accidents */
static void tpad_note_key(void) {
    atomic_set(&tpad_data.last_key_ms, (atomic_val_t)k_uptime_get_32());
    atomic_set(&tpad_data.have_key, 1);
}

static void tpad_click_release(struct k_work *work) {
    struct tpad_data *d = CONTAINER_OF(k_work_delayable_from_work(work), struct tpad_data, click_work);

    k_mutex_lock(&tpad_btn_lock, K_FOREVER);
    if (d->click_pending) {
        d->click_pending = false;
        tpad_key(d, d->click_btn, 0);
    }
    k_mutex_unlock(&tpad_btn_lock);
}

/* press now, release TPAD_CLICK_MS later (the processing thread does not sleep for it) */
static void tpad_click(struct tpad_data *d, uint16_t button) {
    if (!d->click_work_ready) {
        k_work_init_delayable(&d->click_work, tpad_click_release);
        d->click_work_ready = true;
    }
    k_mutex_lock(&tpad_btn_lock, K_FOREVER);
    if (d->click_pending) { /* a click is still held: let it go first */
        k_work_cancel_delayable(&d->click_work);
        d->click_pending = false;
        tpad_key(d, d->click_btn, 0);
    }
    tpad_key(d, button, 1);
    d->click_btn = button;
    d->click_pending = true;
    k_work_reschedule(&d->click_work, K_MSEC(TPAD_CLICK_MS));
    k_mutex_unlock(&tpad_btn_lock);
}

/*
 * Tap = click, tap and hold = drag, palm and typing protection. n = number of fingers (0, 1, 2, 3+).
 *   tap:   one finger, lifted within TAP_MAX_MS, moved less than TAP_MOVE units, no other finger,
 *          no key pressed meanwhile -> a left click when the finger leaves.
 *   drag:  a new touch within DRAG_WINDOW_MS after a tap presses the left button at once and holds
 *          it until the finger leaves (a quick second tap is just a double click).
 *   typing: a touch that starts within TYPING_GUARD_MS after a key press is ignored completely.
 *   palm:  a wide contact (w >= 8) for PALM_PACKETS packets in a row ignores the whole touch.
 * Sets d->block while the finger must not move the cursor.
 */
static void tpad_tap(struct tpad_data *d, int n, uint32_t ms) {
    const bool down = n > 0;

    if (down && !d->was_down) { /* a touch starts */
        d->touch_ms = ms;
        d->tap_ok = true;
        d->tap2_ok = true;
        d->scrolled = false;
        d->multi_seen = false;
        d->max_n = 0;
        d->palm = false;
        d->wide_cnt = 0;
        d->touch_pkts = 0;
        d->start_x = d->start_y = -1;
        d->ignore_typing = TPAD_TYPING_GUARD_MS > 0 && atomic_get(&d->have_key) &&
                           (int32_t)(ms - (uint32_t)atomic_get(&d->last_key_ms)) < TPAD_TYPING_GUARD_MS;
        if (d->ignore_typing) {
            LOG_INF("TPAD: touch ignored (typing)");
        }
        if (d->tap_state == TAP_WAIT && !d->ignore_typing && tpad_mouse_mode(d) &&
            (ms - d->lift_ms) <= TPAD_DRAG_WINDOW_MS) {
            d->tap_state = TAP_DRAG;
            tpad_key(d, INPUT_BTN_0, 1);
            LOG_INF("TPAD: drag, left button down");
        } else {
            d->tap_state = TAP_TOUCH;
        }
    }

    if (down) {
        d->touch_pkts++;
        if (n > d->max_n) {
            d->max_n = n;
        }
        if (n >= 2) {
            d->tap_ok = false;
            d->multi_seen = true;
        }
        if (n >= 3) {
            d->tap2_ok = false;
        }
        if (d->w >= 8) { /* wide contact */
            if (++d->wide_cnt >= TPAD_PALM_PACKETS && !d->palm) {
                d->palm = true;
                LOG_INF("TPAD: palm, touch ignored (w=%d)", d->w);
            }
        } else {
            d->wide_cnt = 0;
        }
        /* the start position is taken after the landing packets, which are not settled */
        if (d->start_x < 0 && d->touch_pkts > TPAD_SUP_DOWN && n == 1) {
            d->start_x = d->f1.x;
            d->start_y = d->f1.y;
        }
        if (d->start_x >= 0 &&
            abs(d->f1.x - d->start_x) + abs(d->f1.y - d->start_y) > TPAD_TAP_MOVE) {
            d->tap_ok = false;
            d->tap2_ok = false;
        }
        if (d->palm || d->ignore_typing) {
            d->tap_ok = false;
            d->tap2_ok = false;
        }
    }
    d->block = d->palm || d->ignore_typing;

    if (!down && d->was_down) { /* the touch ends */
        const bool key_meanwhile = atomic_get(&d->have_key) &&
                                    (int32_t)((uint32_t)atomic_get(&d->last_key_ms) - d->touch_ms) >= 0;

        if (!tpad_mouse_mode(d)) { /* the host makes the gestures */
            if (d->tap_state == TAP_DRAG) {
                tpad_key(d, INPUT_BTN_0, 0);
            }
            d->tap_state = TAP_IDLE;
        } else if (d->tap_state == TAP_DRAG) {
            tpad_key(d, INPUT_BTN_0, 0);
            LOG_INF("TPAD: drag ends, left button up");
            d->tap_state = TAP_IDLE;
        } else if (d->tap_state == TAP_TOUCH && d->max_n == 2 && d->tap2_ok && !d->scrolled &&
                   !key_meanwhile && (ms - d->touch_ms) <= TPAD_TAP_MAX_MS) {
            tpad_click(d, INPUT_BTN_1);
            LOG_INF("TPAD: two-finger tap -> right click (%u ms)", (unsigned)(ms - d->touch_ms));
            d->tap_state = TAP_IDLE;
        } else if (d->tap_state == TAP_TOUCH && d->tap_ok && !key_meanwhile &&
                   (ms - d->touch_ms) <= TPAD_TAP_MAX_MS) {
            tpad_click(d, INPUT_BTN_0);
            LOG_INF("TPAD: tap -> left click (%u ms)", (unsigned)(ms - d->touch_ms));
            d->tap_state = TAP_WAIT;
            d->lift_ms = ms;
        } else {
            d->tap_state = TAP_IDLE;
        }
        d->block = false;
        d->multi_seen = false;
    }
    d->was_down = down;
}

/*
 * Decide whether the move of finger 1 since the previous packet may reach the cursor.
 * Suppressed: the first packets after a finger lands or the finger count changes (positions are
 * not settled yet), the packets while the finger is being lifted (pressure falls), and single
 * packets that jump further than a finger can move in one packet.
 */
static void tpad_motion(struct tpad_data *d, int n) {
    const int x = d->f1.x, y = d->f1.y, z = d->f1.z;
    bool accept = true;

    if (n != 1) {
        tpad_drop_queue(d);
    }
    if (n == 0) {
        d->have_last = false;
        d->sup_left = 0;
        d->jump_cnt = 0;
        d->prev_n = 0;
        d->prev_z = 0;
        d->rem_x = 0;
        d->rem_y = 0;
        return;
    }
    if (d->prev_n == 0) {
        d->sup_left = TPAD_SUP_DOWN;
        d->sup_reason = 1;
    } else if (n != d->prev_n) {
        d->sup_left = TPAD_SUP_COUNT;
        d->sup_reason = 2;
    }
    d->prev_n = n;

    if (d->sup_left > 0) {
        d->sup_left--;
        if (d->sup_reason == 1) {
            d->stat_down++;
        } else {
            d->stat_count++;
        }
        accept = false;
    } else if (d->touch_pkts <= TPAD_LAND_MAX && z - d->prev_z > TPAD_LAND_Z_RISE) {
        d->stat_land++; /* the pressure is still building up: the contact patch grows and drifts */
        accept = false;
    } else if (z < TPAD_HOOKBACK_Z && z < d->prev_z) {
        d->stat_hook++; /* the finger is being lifted: the position is not trustworthy */
        d->last_x = d->have_last ? d->last_x : x;
        d->last_y = d->have_last ? d->last_y : y;
        d->prev_z = z;
        return;
    } else if (d->have_last && (abs(x - d->last_x) + abs(y - d->last_y)) > TPAD_MAX_JUMP &&
               d->jump_cnt < 2) {
        d->jump_cnt++; /* one or two odd samples are dropped; a third one is believed */
        d->stat_jump++;
        d->prev_z = z;
        return;
    }
    d->jump_cnt = 0;
    d->prev_z = z;

    if (accept && d->have_last && n == 1 && !d->block && !d->multi_seen) {
        tpad_send_motion(d, x - d->last_x, y - d->last_y);
    }
    d->last_x = x; /* baseline for the next packet (also while suppressing) */
    d->last_y = y;
    d->have_last = true;
}

/*
 * Two-finger scroll: the centre of the two fingers drives the wheel. The first few packets after
 * the second finger lands are skipped (the positions are not settled), the axis is chosen after
 * 2.5 mm of travel (vertical or horizontal, never both unless AXIS_LOCK is off), and natural
 * scrolling (content follows the fingers) is the default.
 */
static void tpad_scroll(struct tpad_data *d, int n, bool f2_ok) {
    if (!tpad_mouse_mode(d)) {
        d->sc_have = false;
        return;
    }

    const int xr = d->x_res > 0 ? d->x_res : 1;
    const int yr = d->y_res > 0 ? d->y_res : 1;

    if (n != 2 || !f2_ok || d->block) {
        d->sc_have = false;
        if (n == 0) {
            d->sc_acc_x = d->sc_acc_y = 0;
            d->sc_tot_x = d->sc_tot_y = 0;
            d->sc_axis = 0;
        }
        return;
    }

    const int cx = (d->f1.x + d->f2.x) / 2;
    const int cy = (d->f1.y + d->f2.y) / 2;

    if (!d->sc_have) {
        d->sc_have = true;
        d->sc_x = cx;
        d->sc_y = cy;
        d->sc_sup = TPAD_SUP_COUNT;
        return;
    }
    const int dx = cx - d->sc_x;
    const int dy = cy - d->sc_y;

    d->sc_x = cx;
    d->sc_y = cy;
    if (d->sc_sup > 0) {
        d->sc_sup--;
        return;
    }
    if (abs(dx) + abs(dy) > TPAD_MAX_JUMP) {
        return; /* a glitch */
    }

    d->sc_tot_x += abs(dx);
    d->sc_tot_y += abs(dy) * xr / yr; /* the same length for the same finger travel */
    d->sc_acc_x += dx; /* the travel before the axis is chosen is not lost */
    d->sc_acc_y += dy; /* pad y grows upwards */

    if (d->sc_axis == 0) {
        if (d->sc_tot_x + d->sc_tot_y < xr * TPAD_SCROLL_DECIDE_MM10 / 10) {
            return;
        }
        d->sc_axis = !TPAD_SCROLL_AXIS_LOCK ? 3 : (d->sc_tot_x > d->sc_tot_y ? 2 : 1);
        d->scrolled = true;
        LOG_INF("TPAD: two-finger scroll (%s)",
                d->sc_axis == 1 ? "vertical" : (d->sc_axis == 2 ? "horizontal" : "both axes"));
    }

    int unit_x = xr * TPAD_SCROLL_MM10 / 10;
    int unit_y = yr * TPAD_SCROLL_MM10 / 10;
    int wx = 0, wy = 0;

    unit_x = unit_x > 0 ? unit_x : 1;
    unit_y = unit_y > 0 ? unit_y : 1;
    if (d->sc_axis == 2) {
        d->sc_acc_y = 0; /* locked to horizontal */
    } else {
        wy = d->sc_acc_y / unit_y;
        d->sc_acc_y -= wy * unit_y;
    }
    if (d->sc_axis == 1) {
        d->sc_acc_x = 0; /* locked to vertical */
    } else {
        wx = d->sc_acc_x / unit_x;
        d->sc_acc_x -= wx * unit_x;
    }
    if (TPAD_SCROLL_NATURAL) { /* fingers up = content up = the view goes down = wheel down */
        wy = -wy;
        wx = -wx;
    }
    if (wy != 0) {
        tpad_rel(d, INPUT_REL_WHEEL, wy, wx == 0);
    }
    if (wx != 0) {
        tpad_rel(d, INPUT_REL_HWHEEL, wx, true);
    }
}

#if IS_ENABLED(CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_PTP)

/* distance in x-units: the same finger travel counts the same on both axes */
static int tpad_ptp_dist(const struct tpad_data *d, int x1, int y1, int x2, int y2) {
    const int xr = d->x_res > 0 ? d->x_res : 1;
    const int yr = d->y_res > 0 ? d->y_res : 1;

    return abs(x1 - x2) + abs(y1 - y2) * xr / yr;
}

static uint16_t tpad_ptp_x(const struct tpad_data *d, int x) {
    const int v = x - d->cfg->x_min;
    const int max = d->cfg->x_max - d->cfg->x_min;

    return v < 0 ? 0 : (v > max ? max : v);
}

/* the PTP origin is the top left corner, the pad's y grows upwards */
static uint16_t tpad_ptp_y(const struct tpad_data *d, int y) {
    const int v = d->cfg->y_max - y;
    const int max = d->cfg->y_max - d->cfg->y_min;

    return v < 0 ? 0 : (v > max ? max : v);
}

/*
 * One frame per slot-1 packet. The pad gives the slot of a finger in the order the fingers landed,
 * so when the first finger leaves, the second one moves to slot 1. Windows needs a contact id that
 * stays with the finger, so the points are matched to the contacts of the previous frame by
 * distance. A contact that disappears is reported once more with the tip switch off.
 */
static void tpad_ptp_update(struct tpad_data *d, int n, uint32_t ms) {
    /* the second finger counts while its packets keep coming: no pressure hysteresis here, the pad
     * itself says how many fingers there are (w) */
    const bool f2_ok = n >= 2 && d->f2.seen && (ms - d->f2.ms) <= TPAD_PTP_F2_STALE_MS && d->f2.z > 0;
    int ox[2], oy[2], no = 0;

    if (n >= 2 && !f2_ok) {
        d->stat_f2_miss++;
    }
    int assign[2] = {-1, -1};
    bool used[2] = {false, false};

    if (n >= 1) {
        ox[no] = d->f1.x;
        oy[no] = d->f1.y;
        no++;
    }
    if (n >= 2 && f2_ok) {
        ox[no] = d->f2.x;
        oy[no] = d->f2.y;
        no++;
    }

    /* Best assignment of the (at most two) points to the (at most two) tracked contacts: the most
     * matches first, then the smallest total distance. With two points the nearest-first (greedy)
     * rule can swap two fingers that cross; trying all four combinations cannot. */
    {
        int best_n = -1, best_sum = 0;

        for (int a0 = -1; a0 < 2; a0++) {
            for (int a1 = -1; a1 < (no > 1 ? 2 : 0); a1++) {
                const int as[2] = {a0, a1};
                int cnt = 0, sum = 0;
                bool ok = !(a0 >= 0 && a0 == a1);

                for (int j = 0; ok && j < no; j++) {
                    if (as[j] < 0) {
                        continue;
                    }
                    if (!d->pc[as[j]].active) {
                        ok = false;
                        break;
                    }
                    const int dd = tpad_ptp_dist(d, ox[j], oy[j], d->pc[as[j]].x, d->pc[as[j]].y);

                    if (dd > TPAD_PTP_MATCH_MAX) {
                        ok = false;
                        break;
                    }
                    cnt++;
                    sum += dd;
                }
                if (ok && (cnt > best_n || (cnt == best_n && sum < best_sum))) {
                    best_n = cnt;
                    best_sum = sum;
                    for (int j = 0; j < 2; j++) {
                        assign[j] = j < no ? as[j] : -1;
                    }
                }
            }
        }
        for (int j = 0; j < no; j++) {
            if (assign[j] >= 0) {
                used[assign[j]] = true;
            }
        }
    }
    for (int i = 0; i < 2; i++) {
        if (!d->pc[i].active) {
            continue;
        }
        if (used[i]) {
            d->pc[i].miss = 0;
        } else if (n >= 2 && no > 0 && ++d->pc[i].miss < TPAD_PTP_LIFT_GRACE) {
            /* the pad says two or more fingers but this one is missing for a moment: keep it
             * where it was instead of lifting it, a contact that comes and goes breaks gestures */
        } else {
            d->pc[i].active = false;
            d->pc[i].lift = true;
            d->pc[i].miss = 0;
        }
    }
    for (int j = 0; j < no; j++) {
        int id = assign[j];

        if (id < 0) { /* a new finger */
            for (int i = 0; i < 2 && id < 0; i++) {
                if (!d->pc[i].active && !d->pc[i].lift) {
                    id = i;
                }
            }
            if (id < 0) {
                continue;
            }
            d->pc[id].active = true;
        }
        d->pc[id].x = ox[j];
        d->pc[id].y = oy[j];
    }

    /* the third finger: the pad only says "three or more"; it follows the middle of the other two */
    const bool want3 = TPAD_PTP_THIRD && n >= 3;

    if (want3 && !d->pc[2].active) {
        d->pc[2].active = true;
    } else if (!want3 && d->pc[2].active) {
        d->pc[2].active = false;
        d->pc[2].lift = true;
    }
    if (d->pc[2].active) {
        int sx = 0, sy = 0, k = 0;

        for (int i = 0; i < 2; i++) {
            if (d->pc[i].active) {
                sx += d->pc[i].x;
                sy += d->pc[i].y;
                k++;
            }
        }
        if (k > 0) {
            d->pc[2].x = sx / k;
            d->pc[2].y = sy / k;
        }
    }

    struct zmk_touchpad_ptp_frame fr = {0};
    const bool confident = !(d->palm || (TPAD_PTP_TYPING_GUARD && d->ignore_typing));
    int c = 0;

    for (int id = 0; id < 3; id++) {
        if (d->pc[id].active || d->pc[id].lift) {
            fr.contact[c].confidence = confident;
            fr.contact[c].tip = d->pc[id].active;
            fr.contact[c].id = id;
            fr.contact[c].x = tpad_ptp_x(d, d->pc[id].x);
            fr.contact[c].y = tpad_ptp_y(d, d->pc[id].y);
            c++;
        }
    }
    fr.count = c;
    /* the buttons are external ones: button 2 = primary (left), button 3 = secondary (right) */
    fr.buttons = ((d->buttons & TPAD_BTN_LEFT) ? 0x02 : 0) | ((d->buttons & TPAD_BTN_RIGHT) ? 0x04 : 0);

    if (c == 0 && fr.buttons == d->pbuttons) {
        return; /* nothing to tell */
    }
    if (!d->ptp_running) {
        d->ptp_t0 = ms;
        d->ptp_running = true;
    }
    fr.scan_time = (uint16_t)(((ms - d->ptp_t0) * 10) & 0xffff); /* 100 us units */
    zmk_touchpad_ptp_send(&fr);

    /* what is really sent: a line every 200 ms and whenever the number of contacts changes */
    if (fr.count != d->ptp_log_count || (ms - d->ptp_log_ms) >= 200) {
        char text[96];
        int len = snprintf(text, sizeof(text), "count=%d", fr.count);

        for (int i = 0; i < fr.count && len > 0 && len < (int)sizeof(text) - 24; i++) {
            len += snprintf(text + len, sizeof(text) - len, " [id%d %s %u,%u]", fr.contact[i].id,
                            fr.contact[i].tip ? "down" : "up", fr.contact[i].x, fr.contact[i].y);
        }
        LOG_INF("TPAD: PTP sent %s  (pad says n=%d w=%d, f2 %s)", text, n, d->w,
                f2_ok ? "seen" : "missing");
        d->ptp_log_ms = ms;
        d->ptp_log_count = fr.count;
    }

    d->pbuttons = fr.buttons;
    for (int id = 0; id < 3; id++) {
        d->pc[id].lift = false;
    }
    if (!d->pc[0].active && !d->pc[1].active && !d->pc[2].active) {
        d->ptp_running = false;
    }
}

/* the host switched between mouse mode and touchpad mode */
static void tpad_ptp_mode_check(struct tpad_data *d) {
    const bool ptp = tpad_ptp_active(d);

    if (ptp == d->ptp_prev) {
        return;
    }
    d->ptp_prev = ptp;
    if (ptp) { /* to touchpad mode: let go of everything the mouse mode may hold */
        if (d->mouse_btn_down & 1) {
            input_report_key(d->dev, INPUT_BTN_0, 0, true, K_FOREVER);
        }
        if (d->mouse_btn_down & 2) {
            input_report_key(d->dev, INPUT_BTN_1, 0, true, K_FOREVER);
        }
        if (d->mouse_btn_down & 4) {
            input_report_key(d->dev, INPUT_BTN_2, 0, true, K_FOREVER);
        }
        d->mouse_btn_down = 0;
        d->tap_state = TAP_IDLE;
    } else { /* to mouse mode: everything is reported as up */
        struct zmk_touchpad_ptp_frame fr = {0};
        int c = 0;

        for (int id = 0; id < 3; id++) {
            if (d->pc[id].active) {
                fr.contact[c].confidence = true;
                fr.contact[c].tip = false;
                fr.contact[c].id = id;
                fr.contact[c].x = tpad_ptp_x(d, d->pc[id].x);
                fr.contact[c].y = tpad_ptp_y(d, d->pc[id].y);
                c++;
            }
        }
        fr.count = c;
        if (c > 0 || d->pbuttons != 0) {
            zmk_touchpad_ptp_send(&fr);
        }
    }
    memset(d->pc, 0, sizeof(d->pc));
    d->pbuttons = 0;
    d->ptp_running = false;
}

#endif /* PTP */

/*
 * The pad's "three or more fingers" flag (w = 1) flickers while two fingers move. A third finger
 * that appears and disappears in the middle of a two-finger scroll or tap spoils the gesture, so a
 * change between two and three fingers is only believed after it has lasted a few packets. Landing
 * and lifting (0, 1 and the first appearance of two fingers) are not delayed.
 */
static int tpad_stable_n(struct tpad_data *d, int raw) {
    if (raw == d->n_stable) {
        d->n_cnt = 0;
        return raw;
    }
    if (!(raw >= 2 && d->n_stable >= 2)) { /* only 2 <-> 3 is debounced */
        d->n_stable = raw;
        d->n_cnt = 0;
        return raw;
    }
    if (raw == d->n_cand) {
        d->n_cnt++;
    } else {
        d->n_cand = raw;
        d->n_cnt = 1;
    }
    if (d->n_cnt >= (raw >= 3 ? TPAD_THIRD_ON : TPAD_THIRD_OFF)) {
        d->n_stable = raw;
        d->n_cnt = 0;
    }
    return d->n_stable;
}

static inline bool tpad_log_due(const struct tpad_data *d, uint32_t ms) {
#if TPAD_LOG_INTERVAL_MS > 0
    return (ms - d->last_log_ms) >= (uint32_t)TPAD_LOG_INTERVAL_MS;
#else
    ARG_UNUSED(d);
    ARG_UNUSED(ms);
    return true; /* log every packet */
#endif
}

static void tpad_report(struct tpad_data *d, uint32_t ms) {
    /* hysteresis: a finger starts to count at z >= ON and stops only below OFF */
    const bool pos1_ok = d->f1.x > 1;

    d->touch1 = pos1_ok && d->f1.z >= (d->touch1 ? TPAD_Z_OFF : TPAD_Z_ON);
    const bool f1_ok = d->touch1;
    int n;

    if (!f1_ok) {
        n = 0;
    } else if (d->w == 0) {
        n = 2;
    } else if (d->w == 1) {
        n = 3; /* three or more */
    } else {
        n = 1;
    }
    n = tpad_stable_n(d, n);
    d->n_pub = n;

    tpad_tap(d, n, ms);
    tpad_motion(d, n);

    const bool f2_fresh = d->f2.seen && (ms - d->f2.ms) <= TPAD_AGM_STALE_MS;

    d->touch2 = n >= 2 && f2_fresh && d->f2.z >= (d->touch2 ? TPAD_Z_OFF : TPAD_Z_ON);
    const bool f2_ok = d->touch2;

    tpad_scroll(d, n, f2_ok);
#if IS_ENABLED(CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_PTP)
    tpad_ptp_mode_check(d);
    if (tpad_ptp_active(d)) {
        tpad_ptp_update(d, n, ms);
    }
#endif
    const bool changed = n != d->last_n;
    const bool due = tpad_log_due(d, ms);

    if (n == 0 && d->last_n == 0) {
        return;
    }
    if (changed || due) {
        if (n == 0) {
#if IS_ENABLED(CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_PTP)
            if (zmk_touchpad_ptp_active()) {
                uint32_t sent, errors, waits, dropped, forced;

                zmk_touchpad_ptp_get_stats(&sent, &errors, &waits, &dropped, &forced);
                LOG_INF("TPAD: PTP frames sent=%u write-errors=%u endpoint-wait-timeouts=%u "
                        "motion-dropped=%u forced-resets=%u",
                        sent, errors, waits, dropped, forced);
            }
#endif
            LOG_INF("TPAD: queue-max=%u/%d max-irq-lock=%u us restarts=%u", d->q_max,
                    TPAD_PKT_QUEUE_LEN, tpad_max_lock_us, d->reinits);
#if TPAD_USE_PIO
            LOG_INF("TPAD: PIO receiver put back in step %u times", tpad_pio.restarts);
#endif
            LOG_INF("TPAD: all fingers up (dropped=%u bad_sync=%u skipped=%u)  suppressed: down=%u "
                    "count=%u landing=%u hookback=%u jump=%u lift-drift=%u  "
                    "second-finger-missing=%u",
                    d->dropped, d->bad_sync, d->skipped, d->stat_down, d->stat_count, d->stat_land,
                    d->stat_hook, d->stat_jump, d->stat_lift, d->stat_f2_miss);
        } else if (n == 1) {
            LOG_INF("TPAD: 1 finger  x=%d y=%d z=%d w=%d  (%d%% across, %d%% up)  cursor move "
                    "(%d,%d)",
                    d->f1.x, d->f1.y, d->f1.z, d->w, tpad_pct(d->f1.x, d->cfg->x_min, d->cfg->x_max),
                    tpad_pct(d->f1.y, d->cfg->y_min, d->cfg->y_max), d->acc_dx, d->acc_dy);
        } else if (f2_ok) {
            LOG_INF("TPAD: %d%s fingers  f1=(%d,%d z=%d)  f2=(%d,%d z=%d)  w=%d", n,
                    n == 3 ? "+" : "", d->f1.x, d->f1.y, d->f1.z, d->f2.x, d->f2.y, d->f2.z, d->w);
        } else {
            LOG_INF("TPAD: %d%s fingers  f1=(%d,%d z=%d)  f2=none  w=%d", n, n == 3 ? "+" : "",
                    d->f1.x, d->f1.y, d->f1.z, d->w);
        }
        d->last_log_ms = ms;
        d->acc_dx = 0;
        d->acc_dy = 0;
    }
    d->last_n = n;
}

/* packets were lost: the previous position is no good as a base for the next step */
static void tpad_resync_after_loss(struct tpad_data *d) {
    tpad_drop_queue(d);
    d->have_last = false;
    d->jump_cnt = 0;
    d->rem_x = d->rem_y = 0;
    if (d->prev_n > 0) { /* treat it like a finger count change: a few packets are suppressed */
        d->sup_left = TPAD_SUP_COUNT;
        d->sup_reason = 2;
    }
}

static void tpad_handle_packet(struct tpad_data *d, const struct tpad_pkt *pkt) {
    const uint8_t *p = pkt->b;

    if (pkt->gap) {
        tpad_resync_after_loss(d);
    }
    if (pkt->aborted) { /* the pad was switched off or restarted under a finger: no click for it */
        d->tap_ok = false;
        d->tap2_ok = false;
        if (d->tap_state == TAP_WAIT) {
            d->tap_state = TAP_IDLE; /* and no drag with the next touch */
        }
    }
    const int w = ((p[0] & 0x30) >> 2) | ((p[0] & 0x04) >> 1) | ((p[3] & 0x04) >> 2);

    if (w == 2) { /* slot 2 (advanced gesture packet) */
        if (((p[5] & 0x30) >> 4) == 1) {
            d->f2.x = (((p[4] & 0x0f) << 8) | p[1]) << 1;
            d->f2.y = (((p[4] & 0xf0) << 4) | p[2]) << 1;
            d->f2.z = ((p[3] & 0x30) | (p[5] & 0x0f)) << 1;
            d->f2.ms = pkt->ms;
            d->f2.seen = true;
        }
#if IS_ENABLED(CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_PTP)
        /* the touchpad driver gets a fresh second finger every other packet: send a frame for it
         * too, so that neither finger is older than one packet */
        if (IS_ENABLED(CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_PTP_FRAME_ON_AGM) &&
            tpad_ptp_active(d) && d->n_pub >= 2) {
            tpad_ptp_update(d, d->n_pub, pkt->ms);
        }
#endif
        return;
    }

    /* buttons: bit 0 of byte 0 = left, bit 1 = right; a middle button (if the pad has one) is
     * sent as bit 0 of byte 0 XOR byte 3 */
    uint8_t btn = p[0] & (TPAD_BTN_LEFT | TPAD_BTN_RIGHT);

    if (d->has_middle && ((p[0] ^ p[3]) & 0x01)) {
        btn |= TPAD_BTN_MIDDLE;
    }
    if (btn != d->buttons) {
        const uint8_t diff = btn ^ d->buttons;

        if (diff & TPAD_BTN_LEFT) {
            tpad_key(d, INPUT_BTN_0, !!(btn & TPAD_BTN_LEFT));
        }
        if (diff & TPAD_BTN_RIGHT) {
            tpad_key(d, INPUT_BTN_1, !!(btn & TPAD_BTN_RIGHT));
        }
        if (diff & TPAD_BTN_MIDDLE) {
            tpad_key(d, INPUT_BTN_2, !!(btn & TPAD_BTN_MIDDLE));
        }
        d->buttons = btn;
        LOG_INF("TPAD: buttons  left=%d right=%d middle=%d", !!(btn & TPAD_BTN_LEFT),
                !!(btn & TPAD_BTN_RIGHT), !!(btn & TPAD_BTN_MIDDLE));
    }

    /* slot 1 (NEWABS packet) */
    d->f1.x = ((p[3] & 0x10) << 8) | ((p[1] & 0x0f) << 8) | p[4];
    d->f1.y = ((p[3] & 0x20) << 7) | ((p[1] & 0xf0) << 4) | p[5];
    d->f1.z = p[2];
    d->f1.ms = pkt->ms;
    d->w = w;
    tpad_report(d, pkt->ms);
}

static void tpad_proc_thread(void *a, void *b, void *c) {
    struct tpad_data *d = a;
    struct tpad_pkt pkt;

    ARG_UNUSED(b);
    ARG_UNUSED(c);

    while (1) {
        k_msgq_get(&d->pkt_q, &pkt, K_FOREVER);
        tpad_handle_packet(d, &pkt);
    }
}

/* --------------------------------------------------------------- Synaptics setup */

/* "sliced" command: E6, then 4 x (E8, two bits of arg). The whole sequence is repeated on error. */
static int tpad_sliced(const struct tpad_data *d, uint8_t arg) {
    int err = -EIO;

    for (int attempt = 0; attempt < 3 && err; attempt++) {
        if (attempt) {
            tp_drain(d);
            k_msleep(20);
        }
        err = cmd_once(d, 0xE6, NULL, 0);
        for (int i = 6; !err && i >= 0; i -= 2) {
            err = cmd_once(d, 0xE8, NULL, 0);
            if (!err) {
                err = cmd_once(d, (arg >> i) & 3, NULL, 0);
            }
        }
    }
    return err;
}

static int tpad_set_rate(const struct tpad_data *d, uint8_t rate) {
    int err = -EIO;

    for (int attempt = 0; attempt < 3 && err; attempt++) {
        if (attempt) {
            tp_drain(d);
            k_msleep(20);
        }
        err = cmd_once(d, 0xF3, NULL, 0);
        err = err ? err : cmd_once(d, rate, NULL, 0);
    }
    return err;
}

static int tpad_query(const struct tpad_data *d, uint8_t q, uint8_t out[3]) {
    int err = -EIO;

    for (int attempt = 0; attempt < 3 && err; attempt++) {
        if (attempt) {
            tp_drain(d);
            k_msleep(20);
        }
        err = tpad_sliced(d, q);
        err = err ? err : cmd_once(d, 0xE9, out, 3);
    }
    return err;
}

#ifndef TPAD_HOST_TEST
static void tpad_reset_pulse(const struct tpad_data *d) {
    gpio_pin_configure_dt(&d->cfg->rst, GPIO_OUTPUT_INACTIVE);
    k_msleep(50);
    LOG_INF("TPAD: pulsing RST for 600 ms");
    gpio_pin_set_dt(&d->cfg->rst, 1);
    k_msleep(600);
    gpio_pin_set_dt(&d->cfg->rst, 0);
    k_msleep(1000);
}
static void tpad_pins_idle(const struct tpad_data *d) {
    pin_release(DATA(d));
    pin_release(CLK(d));
    k_msleep(50);
}
#else
static void tpad_reset_pulse(const struct tpad_data *d) { ARG_UNUSED(d); }
static void tpad_pins_idle(const struct tpad_data *d) { ARG_UNUSED(d); }
#endif

/* absolute mode, high rate, W mode, hardware gestures off; with sleep = true the pad stops scanning */
static int tpad_set_mode(const struct tpad_data *d, bool sleep) {
    const int err = tpad_sliced(d, TPAD_MODE_ABS_HIGHRATE_W_NOGESTURE | (sleep ? TPAD_MODE_SLEEP : 0));

    return err ? err : tpad_set_rate(d, TPAD_SAMPLE_RATE_AFTER_MODE);
}

/* mode, advanced gesture mode (second finger), enable reporting. Also wakes the pad from sleep. */
static int tpad_start_reporting(const struct tpad_data *d) {
    int err = tpad_set_mode(d, false);

    if (err) {
        LOG_ERR("TPAD: could not switch to absolute mode (%d)", err);
        return err;
    }
    k_msleep(30);

    if (d->has_agm) {
        err = tpad_sliced(d, 0x03);
        err = err ? err : tpad_set_rate(d, TPAD_SAMPLE_RATE_AGM);
        LOG_INF("TPAD: advanced gesture mode %s", err ? "FAILED" : "enabled");
        k_msleep(30);
    }

    err = cmd_once(d, 0xF4, NULL, 0); /* enable reporting */
    if (err) {
        LOG_ERR("TPAD: could not enable reporting (%d)", err);
    }
    return err;
}

static int tpad_init_device(struct tpad_data *d) {
    uint8_t r[3];
    uint32_t cap = 0, ex0c = 0;
    int err;

    tpad_pins_idle(d);
    tpad_reset_pulse(d);
    d->win_n = 0;

    err = cmd_once(d, 0xFF, NULL, 0);
    if (err) {
        LOG_ERR("TPAD: no answer to reset (%d). Check wiring, level shifter and RST.", err);
        return err;
    }
    uint8_t bat = 0, id = 0xff;
    int e1 = tp_read(d, &bat, 2000);
    int e2 = tp_read(d, &id, 200);
    LOG_INF("TPAD: reset result: self-test 0x%02x (%d), id 0x%02x (%d)  [expect aa 00]", bat, e1, id,
            e2);

    if (!tpad_query(d, 0x00, r)) {
        LOG_INF("TPAD: identify %02x %02x %02x -> %s, firmware %d.%d", r[0], r[1], r[2],
                r[1] == 0x47 ? "SYNAPTICS" : "NOT Synaptics", r[2] & 0x0f, r[0]);
        if (r[1] != 0x47) {
            return -ENODEV;
        }
    } else {
        LOG_ERR("TPAD: identify query failed");
        return -EIO;
    }
    if (!tpad_query(d, 0x02, r)) {
        cap = ((uint32_t)r[0] << 16) | (r[1] << 8) | r[2];
    }
    d->has_middle = !!(cap & TPAD_CAP_MIDDLE_BTN);
    if (((cap >> 20) & 7) >= 4 && !tpad_query(d, 0x0c, r)) {
        ex0c = ((uint32_t)r[0] << 16) | (r[1] << 8) | r[2];
    }
    LOG_INF("TPAD: capabilities 0x%06x, ext 0x0c 0x%06x (ADV_GESTURE=%d, middle button=%d)", cap, ex0c,
            !!(ex0c & BIT(19)), d->has_middle);
    if (!tpad_query(d, 0x08, r)) {
        LOG_INF("TPAD: resolution x %d, y %d units/mm", r[0], r[2]);
        if (r[0] > 0 && r[2] > 0) {
            d->x_res = r[0];
            d->y_res = r[2];
        }
    }

    d->has_agm = !!(ex0c & (BIT(19) | BIT(11)));
    d->has_sleep = !!(cap & TPAD_CAP_SLEEP);
    if (!d->has_agm) {
        LOG_WRN("TPAD: pad has no advanced gesture mode, only one finger will be reported");
    }

    err = tpad_start_reporting(d);
    if (err) {
        return err;
    }
    d->identified = true;
    LOG_INF("TPAD: running, put fingers on the pad");
    return 0;
}

/* ---------------------------------------------------------------------- recovery */

/*
 * The pad can restart by itself (noise, a loose connector) and then it is in its power-on mode and
 * silent. Two signs: it sends its reset answer 0xAA 0x00 outside a packet, or a finger was on the pad
 * and the packets simply stopped. In both cases the pad is started again, and the host is told that all
 * fingers are up so that nothing stays pressed.
 */
static bool tpad_stalled(const struct tpad_data *d, uint32_t now) {
    return atomic_get(&d->rx_touching) && (now - (uint32_t)atomic_get(&d->last_pkt_ms)) > (uint32_t)TPAD_STALL_MS;
}

static bool tpad_recover_due(const struct tpad_data *d, uint32_t now) {
    if (!TPAD_RECOVERY) {
        return false;
    }
    if (d->reinits > 0 && (now - (uint32_t)atomic_get(&d->last_reinit_ms)) < TPAD_REINIT_MIN_MS) {
        return false; /* do not restart the pad again and again */
    }
    return atomic_get(&d->reinit_req) || tpad_stalled(d, now);
}

/* an "all fingers up" packet, as if the pad had sent it */
static void tpad_inject_release(struct tpad_data *d) {
    struct tpad_pkt up = {.b = {0x80, 0, 0, 0xC0, 0, 0}, .ms = k_uptime_get_32(), .aborted = true};

    d->win_n = 0;
    atomic_set(&d->rx_touching, 0);
    atomic_set(&d->last_pkt_ms, (atomic_val_t)up.ms);
    if (k_msgq_put(&d->pkt_q, &up, K_NO_WAIT) != 0) {
        d->dropped++;
        d->gap = true;
    } else {
        d->gap = false;
    }
}

/*
 * Quick start: the pad was running before, so its capabilities are known. After its own reset
 * (power back after a plug-in, 0xAA 0x00) it has finished its self-test and only lost its mode:
 * setting the mode and enabling reporting is enough (about 0.1 s instead of the full start-up with
 * the reset pulse, the self-test and the queries, about 2.3 s).
 */
static bool tpad_quick_start(struct tpad_data *d) {
    if (!d->identified) {
        return false;
    }
    tp_drain(d);
    d->win_n = 0;
    if (tpad_start_reporting(d) != 0) {
        return false;
    }
    LOG_INF("TPAD: running again (quick start)");
    return true;
}

static bool tpad_recover(struct tpad_data *d) {
    bool ok = false;

    d->reinits++;
    atomic_set(&d->last_reinit_ms, (atomic_val_t)k_uptime_get_32());
    atomic_set(&d->reinit_req, 0);
    LOG_WRN("TPAD: the pad stopped answering or restarted, starting it again (restart %u)", d->reinits);
    ok = tpad_quick_start(d);
    for (int i = 0; i < TPAD_INIT_ATTEMPTS && !ok; i++) {
        ok = tpad_init_device(d) == 0;
        if (!ok) {
            k_sleep(K_SECONDS(2));
        }
    }
    d->running = ok; /* if not: the receiving thread keeps trying to start the pad */
    atomic_set(&d->reinit_req, 0);
    atomic_set(&d->last_reinit_ms, (atomic_val_t)k_uptime_get_32());
    tpad_inject_release(d);
    if (!ok) {
        LOG_ERR("TPAD: the pad does not come back; trying again");
    }
    return ok;
}

/* ------------------------------------------------------------------- on / off */

/*
 * The pad is on only while the user has not switched it off (keys, zmk_touchpad_set_enabled()) and
 * the USB host is awake. Off: reporting is disabled (F5), the pad is put into its sleep mode if it has
 * one (or held in reset with OFF_HOLDS_RESET), the host is told that all fingers are up, and nothing
 * is read any more, so a touch can neither move the cursor nor wake the host. On: the mode is set
 * again (that also wakes the pad) and reporting is enabled; if the pad does not answer, it gets the
 * full start-up. All of this runs in the receiving thread, which owns the bus.
 */
static atomic_t tpad_user_off;
static atomic_t tpad_host_off;
static K_SEM_DEFINE(tpad_power_sem, 0, 1);

static bool tpad_want_off(void) { return atomic_get(&tpad_user_off) || atomic_get(&tpad_host_off); }

void zmk_touchpad_set_enabled(bool on) {
    if (atomic_set(&tpad_user_off, !on) != !on) {
        LOG_INF("TPAD: switched %s", on ? "on" : "off");
    }
    k_sem_give(&tpad_power_sem);
}

bool zmk_touchpad_is_enabled(void) { return !atomic_get(&tpad_user_off); }

void zmk_touchpad_toggle(void) { zmk_touchpad_set_enabled(!zmk_touchpad_is_enabled()); }

void zmk_touchpad_set_host_asleep(bool asleep) {
    atomic_set(&tpad_host_off, asleep);
    k_sem_give(&tpad_power_sem);
}

#ifndef TPAD_HOST_TEST
static void tpad_hold_reset(const struct tpad_data *d) {
    gpio_pin_configure_dt(&d->cfg->rst, GPIO_OUTPUT_ACTIVE);
}
#else
static void tpad_hold_reset(const struct tpad_data *d) { ARG_UNUSED(d); }
#endif

static void tpad_power_off(struct tpad_data *d) {
    int err = 0;

    if (d->running) {
        err = -EIO;
        for (int i = 0; i < 3 && err; i++) {
            if (i) {
                tp_drain(d); /* a packet may have been on the way */
            }
            err = cmd_once(d, 0xF5, NULL, 0); /* disable reporting */
        }
        if (!err && TPAD_SLEEP_WHEN_OFF && !TPAD_OFF_HOLDS_RESET && d->has_sleep) {
            err = tpad_set_mode(d, true);
        }
        if (err) {
            LOG_WRN("TPAD: the pad did not take the off commands (%d), it is held in reset", err);
        }
    }
    if (TPAD_OFF_HOLDS_RESET || err) {
        tpad_hold_reset(d);
        d->running = false; /* it needs the full start-up when it is switched on */
    }
    tpad_rx_stop(d);
    tpad_inject_release(d);
    d->is_off = true;
    LOG_INF("TPAD: off%s", d->running ? (d->has_sleep && TPAD_SLEEP_WHEN_OFF ? " (pad asleep)" : "")
                                       : " (pad held in reset)");
}

static void tpad_power_on(struct tpad_data *d) {
    int err = -EIO;

    d->is_off = false;
    if (d->running) {
        err = tpad_start_reporting(d); /* also clears the sleep bit */
    }
    if (err) {
        d->running = tpad_init_device(d) == 0; /* if not: the receiving thread keeps trying */
    }
    d->win_n = 0;
    atomic_set(&d->reinit_req, 0);
    atomic_set(&d->rx_touching, 0);
    atomic_set(&d->last_pkt_ms, (atomic_val_t)k_uptime_get_32());
    LOG_INF("TPAD: on%s", d->running ? "" : " (the pad does not answer yet)");
}

#if IS_ENABLED(CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_OFF_WHILE_HOST_ASLEEP) && !defined(TPAD_HOST_TEST)
#include <zmk/event_manager.h>
#include <zmk/events/usb_conn_state_changed.h>
#include <zmk/usb.h>

/* the USB host sleeps: the pad is off, so that a touch does not wake the computer */
static int tpad_usb_listener(const zmk_event_t *eh) {
    zmk_touchpad_set_host_asleep(zmk_usb_get_status() == USB_DC_SUSPEND);
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(tpad_usb, tpad_usb_listener);
ZMK_SUBSCRIPTION(tpad_usb, zmk_usb_conn_state_changed);
#endif

/* start the pad, then read its packets for ever */
static void tpad_rx_thread(void *a, void *b, void *c) {
    struct tpad_data *d = a;

    ARG_UNUSED(b);
    ARG_UNUSED(c);

    /* The pad may be switched on later than the adapter, or be plugged in afterwards: never give
     * up, retry with growing pauses (2 s ... TPAD_START_RETRY_MAX_MS). */
    uint32_t pause_ms = 2000;
    int tries = 0;

    while (!d->running) {
        LOG_INF("TPAD: starting the touchpad (attempt %d)", ++tries);
        if (tpad_init_device(d) == 0) {
            d->running = true;
            break;
        }
        k_sem_take(&tpad_power_sem, K_MSEC(pause_ms));
        pause_ms = pause_ms * 2 > TPAD_START_RETRY_MAX_MS ? TPAD_START_RETRY_MAX_MS : pause_ms * 2;
        if (tpad_want_off()) {
            break; /* switched off before it ever ran: the start-up happens when it is switched on */
        }
    }

    while (1) {
        uint8_t byte;

        if (tpad_want_off() != d->is_off) {
            if (d->is_off) {
                tpad_power_on(d);
            } else {
                tpad_power_off(d);
            }
            continue;
        }
        if (d->is_off) {
            k_sem_take(&tpad_power_sem, K_FOREVER); /* nothing to do until it is switched on */
            continue;
        }
        if (!d->running) { /* a restart failed (pad unplugged?): keep trying, slowly */
            /* meanwhile listen: a pad that is plugged in again announces itself with 0xAA 0x00 */
            const uint32_t t0 = k_uptime_get_32();
            bool announced = false;
            uint8_t prev = 0;

            while (!announced && !tpad_want_off() &&
                   (k_uptime_get_32() - t0) < TPAD_START_RETRY_MAX_MS / 2) {
                if (tp_read(d, &byte, 50) == 0) {
                    announced = prev == 0xAA && byte == 0x00;
                    prev = byte;
                }
            }
            if (tpad_want_off()) {
                continue;
            }
            if (announced) {
                k_msleep(10);
                LOG_INF("TPAD: the pad is back");
            }
            if (announced && tpad_quick_start(d)) {
                d->running = true;
                atomic_set(&d->reinit_req, 0);
                atomic_set(&d->last_reinit_ms, (atomic_val_t)k_uptime_get_32());
                tpad_inject_release(d);
            } else {
                tpad_recover(d);
            }
            continue;
        }
        if (tp_read(d, &byte, 50) == 0) {
            tpad_rx_byte(d, byte);
        }
        if (tpad_recover_due(d, k_uptime_get_32())) {
            tpad_recover(d);
        }
    }
}

#ifndef TPAD_HOST_TEST

#include <zmk/event_manager.h>
#include <zmk/events/keycode_state_changed.h>

/* typing protection: remember when a (non-modifier) key was pressed */
static int tpad_keycode_listener(const zmk_event_t *eh) {
    const struct zmk_keycode_state_changed *ev = as_zmk_keycode_state_changed(eh);

    /* keyboard page 0x07; the modifiers 0xE0..0xE7 do not count (ctrl-click must keep working) */
    if (ev != NULL && ev->state && ev->usage_page == 0x07 &&
        !(ev->keycode >= 0xE0 && ev->keycode <= 0xE7)) {
        tpad_note_key();
    }
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(tpad_typing, tpad_keycode_listener);
ZMK_SUBSCRIPTION(tpad_typing, zmk_keycode_state_changed);

static int tpad_init(const struct device *dev) {
    struct tpad_data *d = dev->data;

    d->dev = dev;
    d->cfg = dev->config;
    d->ptp_owner = true; /* the only instance */
    k_msgq_init(&d->pkt_q, d->pkt_q_buf, sizeof(struct tpad_pkt), TPAD_PKT_QUEUE_LEN);

    if (!gpio_is_ready_dt(&d->cfg->clk) || !gpio_is_ready_dt(&d->cfg->data) ||
        !gpio_is_ready_dt(&d->cfg->rst)) {
        LOG_ERR("TPAD: GPIO controller not ready");
        return -ENODEV;
    }
#if TPAD_USE_PIO
    const int err = tpad_pio_setup(d);

    if (err) {
        return err;
    }
    /* the receiving thread sleeps between bytes: an ordinary priority, above the decoder */
    const int rx_prio = K_PRIO_PREEMPT(11);
#else
    /* lowest priority: it busy-waits for the pad's clock, everything else may preempt it */
    const int rx_prio = K_LOWEST_APPLICATION_THREAD_PRIO;
#endif
    k_thread_create(&d->proc_thread, d->proc_stack, TPAD_THREAD_STACK_SIZE, tpad_proc_thread, d,
                    NULL, NULL, K_PRIO_PREEMPT(12), 0, K_NO_WAIT);
    k_thread_name_set(&d->proc_thread, "tpad_proc");
    k_thread_create(&d->rx_thread, d->rx_stack, TPAD_THREAD_STACK_SIZE, tpad_rx_thread, d, NULL,
                    NULL, rx_prio, 0, K_MSEC(1000));
    k_thread_name_set(&d->rx_thread, "tpad_rx");
    return 0;
}

/* One pad only: the driver keeps its state in one static instance (and the polled receiver busy-waits
 * for the clock, so two of them would starve each other). */
BUILD_ASSERT(DT_NUM_INST_STATUS_OKAY(DT_DRV_COMPAT) <= 1,
             "only one Synaptics PS/2 touchpad is supported");

#if TPAD_USE_PIO
/* The GPIO number as the PIO sees it. GPIO32..47 of the RP2350B sit on a second controller in some
 * Zephyr trees ("raspberrypi,pico-gpio-hi", pin 0 = GPIO32). */
#define TPAD_CTLR_IS_HI_(ctlr) DT_NODE_HAS_COMPAT(ctlr, raspberrypi_pico_gpio_hi)
#define TPAD_CTLR_IS_HI(ctlr) TPAD_CTLR_IS_HI_(ctlr)
#define TPAD_GPIO_NUM(prop)                                                                        \
    (DT_INST_GPIO_PIN(0, prop) + (TPAD_CTLR_IS_HI(DT_GPIO_CTLR(DT_DRV_INST(0), prop)) ? 32 : 0))
#endif

static const struct tpad_config tpad_config = {
    .clk = GPIO_DT_SPEC_INST_GET(0, clk_gpios),
    .data = GPIO_DT_SPEC_INST_GET(0, data_gpios),
    .rst = GPIO_DT_SPEC_INST_GET(0, rst_gpios),
    .x_min = DT_INST_PROP_OR(0, x_min, CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_X_MIN),
    .x_max = DT_INST_PROP_OR(0, x_max, CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_X_MAX),
    .y_min = DT_INST_PROP_OR(0, y_min, CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_Y_MIN),
    .y_max = DT_INST_PROP_OR(0, y_max, CONFIG_ZMK_INPUT_TOUCHPAD_SYNAPTICS_PS2_Y_MAX),
#if TPAD_USE_PIO
    .pio_dev = DEVICE_DT_GET(DT_INST_PHANDLE(0, pio)),
    .clk_gpio = TPAD_GPIO_NUM(clk_gpios),
    .data_gpio = TPAD_GPIO_NUM(data_gpios),
#endif
};

DEVICE_DT_INST_DEFINE(0, &tpad_init, NULL, &tpad_data, &tpad_config, POST_KERNEL, 90, NULL);

#endif /* TPAD_HOST_TEST */
