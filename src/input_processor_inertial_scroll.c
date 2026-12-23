/*
 * Inertial (momentum) scroll input processor for ZMK.
 *
 * Place it in the input-processors of the listener that receives scroll events
 * (INPUT_REL_WHEEL / INPUT_REL_HWHEEL), AFTER any processor that creates them.
 * Real scroll events pass through untouched; once input stops, the processor
 * keeps emitting decaying scroll events. Cursor movement or new scroll input
 * cancels the glide.
 */

#define DT_DRV_COMPAT zmk_input_processor_inertial_scroll

#include <zephyr/device.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/atomic.h>
#include <drivers/input_processor.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#define ABS32(x) ((x) < 0 ? -(x) : (x))
#define RING 8 /* ticks of history used to estimate the release velocity */

enum { AXIS_V = 0, AXIS_H = 1, AXIS_COUNT };
enum phase { PHASE_IDLE, PHASE_ACTIVE, PHASE_COAST };

static const uint16_t axis_code[AXIS_COUNT] = {INPUT_REL_WHEEL, INPUT_REL_HWHEEL};

struct is_config {
    uint16_t tick_ms;
    uint8_t idle_ticks;
    uint8_t decay_percent;
    uint16_t start_threshold;
    uint16_t stop_threshold;
};

struct is_data {
    const struct device *dev;
    const struct device *input_dev;
    struct k_work_delayable work;
    struct k_spinlock lock;
    atomic_t self_events; /* events we emitted that will come back through the chain */
    enum phase phase;
    uint8_t idle_count;
    uint8_t ring_pos;
    int32_t ring[AXIS_COUNT][RING]; /* raw units per tick */
    int32_t window[AXIS_COUNT];     /* raw units received during the current tick */
    int32_t vel[AXIS_COUNT];        /* milli-units per tick */
    int32_t acc[AXIS_COUNT];        /* fractional remainder in milli-units */
};

static void reset_state(struct is_data *data) {
    for (int i = 0; i < AXIS_COUNT; i++) {
        for (int k = 0; k < RING; k++) {
            data->ring[i][k] = 0;
        }
        data->window[i] = 0;
        data->vel[i] = 0;
        data->acc[i] = 0;
    }
    data->ring_pos = 0;
    data->idle_count = 0;
}

static int is_handle_event(const struct device *dev, struct input_event *event, uint32_t param1,
                           uint32_t param2, struct zmk_input_processor_state *state) {
    struct is_data *data = dev->data;
    const struct is_config *cfg = dev->config;
    int axis;

    if (event->type != INPUT_EV_REL) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    if (event->code == INPUT_REL_X || event->code == INPUT_REL_Y) {
        /* Moving the cursor stops a running glide. */
        k_spinlock_key_t key = k_spin_lock(&data->lock);

        if (data->phase == PHASE_COAST) {
            reset_state(data);
            data->phase = PHASE_IDLE;
        }
        k_spin_unlock(&data->lock, key);
        return ZMK_INPUT_PROC_CONTINUE;
    }

    if (event->code == INPUT_REL_WHEEL) {
        axis = AXIS_V;
    } else if (event->code == INPUT_REL_HWHEEL) {
        axis = AXIS_H;
    } else {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    /* Our own inertia output coming back through the chain: pass, don't measure. */
    if (atomic_get(&data->self_events) > 0) {
        atomic_dec(&data->self_events);
        return ZMK_INPUT_PROC_CONTINUE;
    }

    k_spinlock_key_t key = k_spin_lock(&data->lock);

    if (data->phase != PHASE_ACTIVE) {
        /* New user input cancels any running inertia and starts a fresh measurement. */
        reset_state(data);
        data->phase = PHASE_ACTIVE;
    }
    data->idle_count = 0;
    data->window[axis] += event->value;
    if (event->dev != NULL) {
        data->input_dev = event->dev;
    }

    k_spin_unlock(&data->lock, key);

    /* No-op if already pending, so a steady event stream cannot postpone the tick. */
    k_work_schedule(&data->work, K_MSEC(cfg->tick_ms));

    return ZMK_INPUT_PROC_CONTINUE;
}

static void is_work_handler(struct k_work *work) {
    struct k_work_delayable *dwork = k_work_delayable_from_work(work);
    struct is_data *data = CONTAINER_OF(dwork, struct is_data, work);
    const struct is_config *cfg = data->dev->config;
    int32_t out[AXIS_COUNT] = {0, 0};
    bool resched = false;

    k_spinlock_key_t key = k_spin_lock(&data->lock);

    switch (data->phase) {
    case PHASE_ACTIVE: {
        bool any = false;

        for (int i = 0; i < AXIS_COUNT; i++) {
            data->ring[i][data->ring_pos] = data->window[i];
            if (data->window[i] != 0) {
                any = true;
            }
            data->window[i] = 0;
        }
        data->ring_pos = (data->ring_pos + 1) % RING;

        if (any) {
            data->idle_count = 0;
            resched = true;
        } else if (++data->idle_count >= cfg->idle_ticks) {
            /* Input stopped: average the ticks BEFORE the idle ones as release velocity. */
            int n = RING - cfg->idle_ticks;
            bool fast = false;

            for (int i = 0; i < AXIS_COUNT; i++) {
                int32_t sum = 0;

                for (int k = 0; k < n; k++) {
                    int idx = (data->ring_pos + RING - 1 - cfg->idle_ticks - k) % RING;

                    sum += data->ring[i][idx];
                }
                int32_t v = sum * 1000 / n;

                if (ABS32(v) >= cfg->start_threshold) {
                    data->vel[i] = v;
                    fast = true;
                } else {
                    data->vel[i] = 0;
                }
                data->acc[i] = 0;
            }
            data->phase = fast ? PHASE_COAST : PHASE_IDLE;
            resched = fast;
        } else {
            resched = true;
        }
        break;
    }
    case PHASE_COAST: {
        bool any = false;

        for (int i = 0; i < AXIS_COUNT; i++) {
            int32_t v = data->vel[i] * cfg->decay_percent / 100;

            if (ABS32(v) < cfg->stop_threshold) {
                v = 0;
            }
            data->vel[i] = v;
            data->acc[i] += v;
            out[i] = data->acc[i] / 1000;
            data->acc[i] -= out[i] * 1000;
            if (v != 0) {
                any = true;
            }
        }
        if (any) {
            resched = true;
        } else {
            data->phase = PHASE_IDLE;
        }
        break;
    }
    default:
        break;
    }

    const struct device *input_dev = data->input_dev;

    k_spin_unlock(&data->lock, key);

    if (input_dev != NULL) {
        int last = -1;

        for (int i = 0; i < AXIS_COUNT; i++) {
            if (out[i] != 0) {
                last = i;
            }
        }
        for (int i = 0; i < AXIS_COUNT; i++) {
            if (out[i] == 0) {
                continue;
            }
            atomic_inc(&data->self_events);
            int ret = input_report_rel(input_dev, axis_code[i], out[i], i == last, K_NO_WAIT);

            if (ret < 0) {
                atomic_dec(&data->self_events);
                LOG_WRN("inertial scroll report failed: %d", ret);
            }
        }
    }

    if (resched) {
        k_work_schedule(&data->work, K_MSEC(cfg->tick_ms));
    }
}

static int is_init(const struct device *dev) {
    struct is_data *data = dev->data;

    data->dev = dev;
    k_work_init_delayable(&data->work, is_work_handler);
    return 0;
}

static const struct zmk_input_processor_driver_api is_driver_api = {
    .handle_event = is_handle_event,
};

#define IS_INST(n)                                                                                 \
    BUILD_ASSERT(DT_INST_PROP(n, idle_ticks) >= 1 && DT_INST_PROP(n, idle_ticks) < RING,           \
                 "idle-ticks must be 1..7");                                                       \
    static struct is_data is_data_##n = {};                                                        \
    static const struct is_config is_config_##n = {                                                \
        .tick_ms = DT_INST_PROP(n, tick_ms),                                                       \
        .idle_ticks = DT_INST_PROP(n, idle_ticks),                                                 \
        .decay_percent = DT_INST_PROP(n, decay_percent),                                           \
        .start_threshold = DT_INST_PROP(n, start_threshold),                                       \
        .stop_threshold = DT_INST_PROP(n, stop_threshold),                                         \
    };                                                                                             \
    DEVICE_DT_INST_DEFINE(n, is_init, NULL, &is_data_##n, &is_config_##n, POST_KERNEL,             \
                          CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &is_driver_api);

DT_INST_FOREACH_STATUS_OKAY(IS_INST)
