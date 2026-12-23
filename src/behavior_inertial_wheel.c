/*
 * Behavior that turns a key/encoder tick into an INPUT_REL_WHEEL input event.
 *
 *   param1 = 0 : wheel +1 (scroll up)
 *   param1 = 1 : wheel -1 (scroll down)
 */

#define DT_DRV_COMPAT zmk_behavior_inertial_wheel

#include <zephyr/device.h>
#include <zephyr/input/input.h>
#include <zephyr/logging/log.h>
#include <drivers/behavior.h>
#include <zmk/behavior.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

struct iw_config {
    const char *input_device_name;
};

static int iw_pressed(struct zmk_behavior_binding *binding,
                      struct zmk_behavior_binding_event event) {
    const struct device *dev = zmk_behavior_get_binding(binding->behavior_dev);
    const struct iw_config *cfg = dev->config;

    /* Looked up lazily: the input device is initialized after this behavior. */
    const struct device *input_dev = device_get_binding(cfg->input_device_name);

    if (input_dev == NULL) {
        LOG_WRN("input device %s not found", cfg->input_device_name);
        return -ENODEV;
    }

    int ret = input_report_rel(input_dev, INPUT_REL_WHEEL, binding->param1 == 0 ? 1 : -1, true,
                               K_NO_WAIT);

    if (ret < 0) {
        LOG_WRN("inertial wheel report failed: %d", ret);
        return ret;
    }
    return ZMK_BEHAVIOR_OPAQUE;
}

static int iw_released(struct zmk_behavior_binding *binding,
                       struct zmk_behavior_binding_event event) {
    return ZMK_BEHAVIOR_OPAQUE;
}

static const struct behavior_driver_api iw_driver_api = {
    .binding_pressed = iw_pressed,
    .binding_released = iw_released,
    .locality = BEHAVIOR_LOCALITY_CENTRAL,
#if IS_ENABLED(CONFIG_ZMK_BEHAVIOR_METADATA)
    .get_parameter_metadata = zmk_behavior_get_empty_param_metadata,
#endif
};

#define IW_INIT_PRIORITY CONFIG_KERNEL_INIT_PRIORITY_DEFAULT

#define IW_INST(n)                                                                                 \
    static const struct iw_config iw_config_##n = {                                                \
        .input_device_name = DT_INST_PROP(n, input_device_name),                                   \
    };                                                                                             \
    BEHAVIOR_DT_INST_DEFINE(n, NULL, NULL, NULL, &iw_config_##n, POST_KERNEL,                      \
                            IW_INIT_PRIORITY, &iw_driver_api);

DT_INST_FOREACH_STATUS_OKAY(IW_INST)
