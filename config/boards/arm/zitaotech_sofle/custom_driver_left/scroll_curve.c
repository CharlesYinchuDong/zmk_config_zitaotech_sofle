/*
 * scroll_curve.c - Non-linear scroll curve ZMK input processor
 * Finer, slower low-speed control while ramping smoothly to full max speed.
 *
 * SPDX-License-Identifier: MIT
 */

#define DT_DRV_COMPAT zmk_input_processor_scroll_curve

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/input/input.h>
#include <drivers/input_processor.h>

/* Divisor interpolates smoothly from SCROLL_DIV_SLOW (gentle push)
 * down to SCROLL_DIV_FAST (firm push >= SCROLL_RAMP_MAX). */
#define SCROLL_DIV_SLOW  18.0f
#define SCROLL_DIV_FAST  8.0f
#define SCROLL_RAMP_MAX  16.0f
#define SCROLL_IDLE_MS   300

struct scroll_curve_data {
    float res_v;
    float res_h;
    uint32_t last_ms;
};

static int scroll_curve_handle_event(const struct device *dev, struct input_event *event,
                                     uint32_t param1, uint32_t param2,
                                     struct zmk_input_processor_state *state) {
    ARG_UNUSED(param1);
    ARG_UNUSED(param2);
    ARG_UNUSED(state);

    if (event->type != INPUT_EV_REL) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    struct scroll_curve_data *data = dev->data;
    float *res = NULL;

    if (event->code == INPUT_REL_WHEEL) {
        res = &data->res_v;
    } else if (event->code == INPUT_REL_HWHEEL) {
        res = &data->res_h;
    } else {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    uint32_t now = k_uptime_get_32();
    if (now - data->last_ms > SCROLL_IDLE_MS) {
        data->res_v = 0.0f;
        data->res_h = 0.0f;
    }
    data->last_ms = now;

    int32_t val = event->value;
    if (val == 0) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    float abs_v = (float)(val < 0 ? -val : val);
    float t = abs_v / SCROLL_RAMP_MAX;
    if (t > 1.0f) {
        t = 1.0f;
    }

    float divisor = SCROLL_DIV_SLOW - (SCROLL_DIV_SLOW - SCROLL_DIV_FAST) * t;
    *res += ((float)val) / divisor;

    int32_t out = (int32_t)(*res);
    *res -= (float)out;

    event->value = out;
    return ZMK_INPUT_PROC_CONTINUE;
}

static const struct zmk_input_processor_driver_api scroll_curve_driver_api = {
    .handle_event = scroll_curve_handle_event,
};

static int scroll_curve_init(const struct device *dev) {
    struct scroll_curve_data *data = dev->data;
    data->res_v = 0.0f;
    data->res_h = 0.0f;
    data->last_ms = 0;
    return 0;
}

#define SCROLL_CURVE_INST(n)                                                                       \
    static struct scroll_curve_data scroll_curve_data_##n;                                         \
    DEVICE_DT_INST_DEFINE(n, scroll_curve_init, NULL, &scroll_curve_data_##n, NULL, POST_KERNEL,   \
                          CONFIG_KERNEL_INIT_PRIORITY_DEVICE, &scroll_curve_driver_api);

DT_INST_FOREACH_STATUS_OKAY(SCROLL_CURVE_INST)
