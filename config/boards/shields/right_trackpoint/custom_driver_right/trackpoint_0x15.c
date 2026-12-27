/*
 * TrackPoint HID over I2C Driver (Zephyr Input Subsystem)
 * Dedicated cursor with smooth sub-pixel accumulation & exponential acceleration
 * Copyright (c) 2025 ZitaoTech
 * SPDX-License-Identifier: MIT
 */

#define DT_DRV_COMPAT zmk_trackpoint

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/input/input.h>
#include <zephyr/logging/log.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>

#include <stdlib.h>
#include <math.h>

#include "custom_led.h"

LOG_MODULE_REGISTER(trackpoint, LOG_LEVEL_INF);

/* ========= Dedicated Work Queue ========= */
#define TP_WORKQ_STACK_SIZE 2048
#define TP_WORKQ_PRIORITY 5

static struct k_mutex trackpoint_i2c_mutex;

K_THREAD_STACK_DEFINE(tp_workq_stack, TP_WORKQ_STACK_SIZE);
static struct k_work_q tp_workq;

/* ========= Cursor Speed & Sensitivity (from Kconfig) ========= */
#define MOUSE_BASE_SPEED (CONFIG_TRACKPOINT_MOUSE_BASE_SPEED_PERCENT / 100.0f)
#define MOUSE_SENS_BASE  (CONFIG_TRACKPOINT_MOUSE_SENS_BASE_PERCENT / 100.0f)
#define MOUSE_SENS_STEP  (CONFIG_TRACKPOINT_MOUSE_SENS_STEP_PERCENT / 100.0f)

/* ========= Hardware Constants ========= */
#define MOTION_GPIO_NODE       DT_NODELABEL(gpio0)
#define MOTION_GPIO_PIN        14
#define MOTION_GPIO_FLAGS      (GPIO_ACTIVE_LOW | GPIO_PULL_UP)
#define TRACKPOINT_PACKET_LEN  7
#define TRACKPOINT_MAGIC_BYTE0 0x50
#define TRACKPOINT_WDT_TIMEOUT 200

static uint32_t last_activity_time = 0;

struct trackpoint_config {
    struct i2c_dt_spec i2c;
    struct gpio_dt_spec motion_gpio;
};

struct trackpoint_data {
    const struct device *dev;
    struct k_work work;
    struct gpio_callback motion_cb_data;
    struct k_work_delayable enable_irq_work;
    uint32_t last_packet_time;
    float mouse_res_x;
    float mouse_res_y;
};

/* ========= Exponential Acceleration ========= */
#ifdef CONFIG_TRACKPOINT_EXPONENTIAL
#define TP_MAX_MULT 2.0f
static inline float trackpoint_exponential_factor(int8_t dx, int8_t dy, uint32_t delta_ms) {
    if (delta_ms == 0) {
        delta_ms = 1;
    }

    int dist = abs(dx) + abs(dy);
    if (dist < 1) {
        return 1.0f;
    }

    float speed = (float)dist / (float)delta_ms;
    float mult = expf(speed * 1.307357f);

    return (mult > TP_MAX_MULT) ? TP_MAX_MULT : mult;
}
#endif

/* ========= I2C Packet Read ========= */
static int trackpoint_read_packet(const struct device *dev, int8_t *dx, int8_t *dy) {
    const struct trackpoint_config *cfg = dev->config;
    uint8_t buf[TRACKPOINT_PACKET_LEN] = {0};

    if (k_mutex_lock(&trackpoint_i2c_mutex, K_NO_WAIT) != 0) {
        return -EBUSY;
    }

    int ret = i2c_read_dt(&cfg->i2c, buf, TRACKPOINT_PACKET_LEN);
    k_mutex_unlock(&trackpoint_i2c_mutex);

    if (ret < 0) {
        return ret;
    }
    if (buf[0] != TRACKPOINT_MAGIC_BYTE0) {
        return -EIO;
    }

    *dx = (int8_t)buf[2];
    *dy = (int8_t)buf[3];
    return 0;
}

static void trackpoint_work_cb(struct k_work *work) {
    struct trackpoint_data *data = CONTAINER_OF(work, struct trackpoint_data, work);
    const struct device *dev = data->dev;

    uint32_t now = k_uptime_get_32();

    if (now - last_activity_time > TRACKPOINT_WDT_TIMEOUT) {
        data->mouse_res_x = 0.0f;
        data->mouse_res_y = 0.0f;
        return;
    }

    int8_t dx = 0, dy = 0;
    int ret = trackpoint_read_packet(dev, &dx, &dy);
    if (ret != 0) {
        return;
    }

    last_activity_time = now;

    if (dx != 0 || dy != 0) {
        uint8_t tp_led_brt = custom_led_get_last_valid_brightness();
        float tp_factor = MOUSE_SENS_BASE + MOUSE_SENS_STEP * tp_led_brt;

#ifdef CONFIG_TRACKPOINT_EXPONENTIAL
        uint32_t delta = now - data->last_packet_time;
        float exp_mult = trackpoint_exponential_factor(dx, dy, delta);
#else
        float exp_mult = 1.0f;
#endif

        float fx = -((float)dx * MOUSE_BASE_SPEED * tp_factor * exp_mult) + data->mouse_res_x;
        float fy = -((float)dy * MOUSE_BASE_SPEED * tp_factor * exp_mult) + data->mouse_res_y;

        int out_x = (int)fx;
        int out_y = (int)fy;
        data->mouse_res_x = fx - (float)out_x;
        data->mouse_res_y = fy - (float)out_y;

        if (out_x != 0 || out_y != 0) {
            input_report_rel(dev, INPUT_REL_X, out_x, false, K_NO_WAIT);
            input_report_rel(dev, INPUT_REL_Y, out_y, true, K_NO_WAIT);
        }
    }

    data->last_packet_time = now;
    k_msleep(5);
}

static void motion_isr(const struct device *port, struct gpio_callback *cb, uint32_t pins) {
    ARG_UNUSED(port);
    ARG_UNUSED(pins);

    struct trackpoint_data *data = CONTAINER_OF(cb, struct trackpoint_data, motion_cb_data);
    last_activity_time = k_uptime_get_32();
    k_work_submit_to_queue(&tp_workq, &data->work);
}

static void trackpoint_enable_irq_work_cb(struct k_work *work) {
    struct k_work_delayable *dwork = CONTAINER_OF(work, struct k_work_delayable, work);
    struct trackpoint_data *data = CONTAINER_OF(dwork, struct trackpoint_data, enable_irq_work);
    const struct trackpoint_config *cfg = data->dev->config;

    gpio_pin_interrupt_configure_dt(&cfg->motion_gpio, GPIO_INT_EDGE_TO_ACTIVE);
    LOG_INF("TrackPoint IRQ enabled (delayed)");
}

static int trackpoint_init(const struct device *dev) {
    const struct trackpoint_config *cfg = dev->config;
    struct trackpoint_data *data = dev->data;

    if (!i2c_is_ready_dt(&cfg->i2c)) {
        return -ENODEV;
    }
    if (!gpio_is_ready_dt(&cfg->motion_gpio)) {
        return -ENODEV;
    }

    k_mutex_init(&trackpoint_i2c_mutex);

    data->dev = dev;
    data->last_packet_time = k_uptime_get_32();
    data->mouse_res_x = 0.0f;
    data->mouse_res_y = 0.0f;

    k_work_init(&data->work, trackpoint_work_cb);

    k_work_queue_start(&tp_workq, tp_workq_stack, K_THREAD_STACK_SIZEOF(tp_workq_stack),
                       TP_WORKQ_PRIORITY, NULL);

    gpio_pin_configure_dt(&cfg->motion_gpio, GPIO_INPUT);
    gpio_init_callback(&data->motion_cb_data, motion_isr, BIT(cfg->motion_gpio.pin));
    gpio_add_callback(cfg->motion_gpio.port, &data->motion_cb_data);

    k_work_init_delayable(&data->enable_irq_work, trackpoint_enable_irq_work_cb);
    k_work_schedule(&data->enable_irq_work, K_MSEC(200));

    LOG_INF("TrackPoint driver initialized");
    return 0;
}

#define TRACKPOINT_DEFINE(inst)                                                                    \
    static struct trackpoint_data trackpoint_data_##inst;                                          \
    static const struct trackpoint_config trackpoint_config_##inst = {                             \
        .i2c = I2C_DT_SPEC_INST_GET(inst),                                                         \
        .motion_gpio = {.port = DEVICE_DT_GET(MOTION_GPIO_NODE),                                   \
                        .pin = MOTION_GPIO_PIN,                                                    \
                        .dt_flags = MOTION_GPIO_FLAGS},                                            \
    };                                                                                             \
    DEVICE_DT_INST_DEFINE(inst, trackpoint_init, NULL, &trackpoint_data_##inst,                    \
                          &trackpoint_config_##inst, POST_KERNEL, 70, NULL);

DT_INST_FOREACH_STATUS_OKAY(TRACKPOINT_DEFINE);
