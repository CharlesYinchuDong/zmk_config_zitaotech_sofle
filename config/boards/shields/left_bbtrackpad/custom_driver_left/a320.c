/*
 * A320 Optical TrackPad Driver (Dedicated 1:1 Smooth 2D Scroll)
 * Zero-deadlock active GPIO monitor (6 ms) while awake + IRQ wakeup from idle
 * Copyright (c) 2025 ZitaoTech
 * SPDX-License-Identifier: MIT
 */

#define DT_DRV_COMPAT avago_a320

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/input/input.h>
#include <zephyr/logging/log.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>

#include <zmk/activity.h>
#include <zmk/event_manager.h>
#include <zmk/events/position_state_changed.h>

#include <stdlib.h>

#include "a320.h"

LOG_MODULE_REGISTER(a320, CONFIG_A320_LOG_LEVEL);

/* ========= Dedicated Work Queue ========= */
#define A320_WORKQ_STACK_SIZE 2048
#define A320_WORKQ_PRIORITY 5

K_THREAD_STACK_DEFINE(a320_workq_stack, A320_WORKQ_STACK_SIZE);
static struct k_work_q a320_workq;
static struct k_mutex a320_i2c_mutex;

/* ========= Scroll Tuning (from Kconfig / left_bbtrackpad.conf) ========= */
#define SCROLL_X_DIR        CONFIG_A320_SCROLL_X_DIR
#define SCROLL_Y_DIR        CONFIG_A320_SCROLL_Y_DIR
#define SCROLL_DEADZONE     CONFIG_A320_SCROLL_DEADZONE
#define SCROLL_INPUT_MAX    CONFIG_A320_SCROLL_INPUT_MAX
#define SCROLL_DIVISOR_SLOW ((float)CONFIG_A320_SCROLL_DIVISOR_SLOW)
#define SCROLL_DIVISOR_FAST ((float)CONFIG_A320_SCROLL_DIVISOR_FAST)

/* ========= Polling & Idle Timing ========= */
#define A320_POLL_INTERVAL_MS 6   /* ~166 Hz GPIO check while active (0 I2C when untouched) */
#define A320_TOUCH_IDLE_MS    120 /* LED touch-off grace window */
#define A320_RESIDUE_RESET_MS 350 /* Keep sub-tick residue across brief pauses */

/* ========= Hardware Constants ========= */
#define MOTION_GPIO_NODE  DT_NODELABEL(gpio0)
#define MOTION_GPIO_PIN   5
#define MOTION_GPIO_FLAGS (GPIO_ACTIVE_LOW | GPIO_PULL_UP)
#define A320_PACKET_LEN   3

static bool touched = false;

struct a320_config {
    struct i2c_dt_spec i2c;
    struct gpio_dt_spec motion_gpio;
};

struct a320_data {
    const struct device *dev;
    struct k_work_delayable poll_work;
    struct k_work_delayable enable_irq_work;
    struct gpio_callback motion_cb_data;
    uint32_t last_motion_time;
    float scroll_res_x;
    float scroll_res_y;
};

static struct a320_data *g_a320_data = NULL;

/* ========= Single-packet I2C read ========= */
static int a320_read_packet(const struct device *dev, int8_t *dx, int8_t *dy) {
    const struct a320_config *cfg = dev->config;
    uint8_t buf[A320_PACKET_LEN] = {0};
    uint8_t reg = 0x82;
    int ret = 0;

    k_mutex_lock(&a320_i2c_mutex, K_FOREVER);

    ret = i2c_write_dt(&cfg->i2c, &reg, 1);
    if (ret < 0) {
        goto out;
    }

    ret = i2c_burst_read_dt(&cfg->i2c, 0x82, buf, sizeof(buf));
    if (ret < 0) {
        goto out;
    }

    *dx = (int8_t)buf[1];
    *dy = -(int8_t)buf[2];

out:
    k_mutex_unlock(&a320_i2c_mutex);
    return ret;
}

/* ========= Smooth 1:1 scroll with fractional accumulator ========= */
static inline void process_scroll_axis(const struct device *dev, int delta, float *residue,
                                       uint16_t input_code, int dir_mult) {
    int abs_delta = abs(delta);
    if (abs_delta <= SCROLL_DEADZONE) {
        return;
    }

    int clamped = (abs_delta > SCROLL_INPUT_MAX) ? SCROLL_INPUT_MAX : abs_delta;
    float t = (float)clamped / (float)SCROLL_INPUT_MAX;
    t = t * t;

    float divisor = SCROLL_DIVISOR_SLOW - (SCROLL_DIVISOR_SLOW - SCROLL_DIVISOR_FAST) * t;
    if (divisor < 1.0f) {
        divisor = 1.0f;
    }

    *residue += ((float)(delta * dir_mult)) / divisor;

    int16_t ticks = (int16_t)(*residue);
    if (ticks != 0) {
        input_report_rel(dev, input_code, ticks, true, K_MSEC(5));
        *residue -= (float)ticks;
    }
}

/* ========= Active GPIO Poll Work Handler ========= */
static void a320_poll_work_cb(struct k_work *work) {
    struct k_work_delayable *dwork = CONTAINER_OF(work, struct k_work_delayable, work);
    struct a320_data *data = CONTAINER_OF(dwork, struct a320_data, poll_work);
    const struct device *dev = data->dev;
    const struct a320_config *cfg = dev->config;

    uint32_t now = k_uptime_get_32();

    /* Only hit I2C when MOTION pin is physically LOW (active) */
    if (gpio_pin_get_dt(&cfg->motion_gpio) > 0) {
        int8_t dx = 0, dy = 0;
        int ret = a320_read_packet(dev, &dx, &dy);

        if (ret == 0 && (dx != 0 || dy != 0)) {
            data->last_motion_time = now;
            touched = true;

            /* Favor vertical scrolling unless gesture is clearly horizontal (1.5:1),
             * and never decay the active axis residual mid-gesture. */
            int abs_dx = abs(dx);
            int abs_dy = abs(dy);

            if (abs_dx * 2 >= abs_dy * 3) {
                /* Clearly horizontal: macOS Natural Scroll swipe RIGHT (dx > 0) -> HWHEEL > 0 */
                process_scroll_axis(dev, dx, &data->scroll_res_x, INPUT_REL_HWHEEL, SCROLL_X_DIR);
            } else {
                /* Vertical: macOS Natural Scroll swipe UP (dy < 0) -> WHEEL > 0 */
                process_scroll_axis(dev, -dy, &data->scroll_res_y, INPUT_REL_WHEEL, SCROLL_Y_DIR);
            }
        }
    }

    uint32_t idle_ms = now - data->last_motion_time;

    if (idle_ms >= A320_TOUCH_IDLE_MS) {
        touched = false;
    }

    if (idle_ms >= A320_RESIDUE_RESET_MS) {
        data->scroll_res_x = 0.0f;
        data->scroll_res_y = 0.0f;
    }

    /* Stay actively monitoring GPIO while keyboard is awake so a stuck-LOW MOTION pin
     * can never deadlock; stop completely once ZMK goes idle/sleep to save battery. */
    if (zmk_activity_get_state() == ZMK_ACTIVITY_ACTIVE || idle_ms < A320_RESIDUE_RESET_MS) {
        k_work_reschedule_for_queue(&a320_workq, &data->poll_work, K_MSEC(A320_POLL_INTERVAL_MS));
    }
}

/* ========= GPIO Wakeup ISR (wakes from ZMK idle/sleep) ========= */
static void motion_isr(const struct device *port, struct gpio_callback *cb, uint32_t pins) {
    ARG_UNUSED(port);
    ARG_UNUSED(pins);

    struct a320_data *data = CONTAINER_OF(cb, struct a320_data, motion_cb_data);
    data->last_motion_time = k_uptime_get_32();
    k_work_schedule_for_queue(&a320_workq, &data->poll_work, K_NO_WAIT);
}

/* ========= Keypress Wakeup (restarts active monitor after ZMK idle) ========= */
static int a320_wake_listener_cb(const zmk_event_t *eh) {
    ARG_UNUSED(eh);

    if (g_a320_data != NULL) {
        k_work_schedule_for_queue(&a320_workq, &g_a320_data->poll_work, K_NO_WAIT);
    }
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(a320_wake_listener, a320_wake_listener_cb);
ZMK_SUBSCRIPTION(a320_wake_listener, zmk_position_state_changed);

bool tp_is_touched(void) { return touched; }

static void a320_enable_irq_work_cb(struct k_work *work) {
    struct k_work_delayable *dwork = CONTAINER_OF(work, struct k_work_delayable, work);
    struct a320_data *data = CONTAINER_OF(dwork, struct a320_data, enable_irq_work);
    const struct a320_config *cfg = data->dev->config;

    gpio_pin_interrupt_configure_dt(&cfg->motion_gpio, GPIO_INT_EDGE_TO_ACTIVE);
    k_work_schedule_for_queue(&a320_workq, &data->poll_work, K_NO_WAIT);

    LOG_INF("A320 active monitor & wakeup IRQ enabled");
}

/* ========= Initialization ========= */
static int a320_init(const struct device *dev) {
    const struct a320_config *cfg = dev->config;
    struct a320_data *data = dev->data;

    if (!i2c_is_ready_dt(&cfg->i2c)) {
        return -ENODEV;
    }
    if (!gpio_is_ready_dt(&cfg->motion_gpio)) {
        return -ENODEV;
    }

    k_mutex_init(&a320_i2c_mutex);

    data->dev = dev;
    data->last_motion_time = k_uptime_get_32();
    data->scroll_res_x = 0.0f;
    data->scroll_res_y = 0.0f;
    g_a320_data = data;

    k_work_init_delayable(&data->poll_work, a320_poll_work_cb);
    k_work_init_delayable(&data->enable_irq_work, a320_enable_irq_work_cb);

    k_work_queue_start(&a320_workq, a320_workq_stack, K_THREAD_STACK_SIZEOF(a320_workq_stack),
                       A320_WORKQ_PRIORITY, NULL);

    gpio_pin_configure_dt(&cfg->motion_gpio, GPIO_INPUT);
    gpio_init_callback(&data->motion_cb_data, motion_isr, BIT(cfg->motion_gpio.pin));
    gpio_add_callback(cfg->motion_gpio.port, &data->motion_cb_data);

    k_work_schedule(&data->enable_irq_work, K_MSEC(200));

    LOG_INF("A320 dedicated 1:1 scroll driver initialized");
    return 0;
}

#define A320_DEFINE(inst)                                                                          \
    static struct a320_data a320_data_##inst;                                                      \
    static const struct a320_config a320_config_##inst = {                                         \
        .i2c = I2C_DT_SPEC_INST_GET(inst),                                                         \
        .motion_gpio = {.port = DEVICE_DT_GET(MOTION_GPIO_NODE),                                   \
                        .pin = MOTION_GPIO_PIN,                                                    \
                        .dt_flags = MOTION_GPIO_FLAGS},                                            \
    };                                                                                             \
    DEVICE_DT_INST_DEFINE(inst, a320_init, NULL, &a320_data_##inst, &a320_config_##inst,           \
                          POST_KERNEL, 70, NULL);

DT_INST_FOREACH_STATUS_OKAY(A320_DEFINE);
