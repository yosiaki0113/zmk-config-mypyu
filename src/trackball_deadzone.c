/*
 * Pyuron Runtime Trackball Deadzone Input Processor
 *
 * Filters out tiny accidental trackball movements (counts below threshold)
 * BEFORE the downstream runtime input processor (cormoran_rip) sees them,
 * preventing accidental cursor movement and accidental Auto Mouse Layer
 * activation while typing.
 *
 * Exposes live-editable thresholds via cormoran_custom_settings under
 * subsystem "pyuron_dz":
 *   - "dz_l" (INT32): 0..200 counts for Left ball  (0 = disabled)
 *   - "dz_r" (INT32): 0..200 counts for Right ball (0 = disabled)
 */

#define DT_DRV_COMPAT pyuron_input_processor_deadzone

#include <string.h>
#include <zephyr/device.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <cormoran/zmk/custom_settings.h>
#include <drivers/input_processor.h>
#include <zmk/event_manager.h>

#if IS_ENABLED(CONFIG_ZMK_STUDIO_RPC)
#include <zmk/studio/custom.h>
#endif

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#define PYURON_DZ_SUBSYSTEM_ID "pyuron_dz"
#define PYURON_DZ_MAX_THRESHOLD 200
#define PYURON_DZ_IDLE_RESET_MS 500

#if IS_ENABLED(CONFIG_ZMK_STUDIO_RPC)
static struct zmk_rpc_custom_subsystem_meta pyuron_dz_meta = {
    ZMK_RPC_CUSTOM_SUBSYSTEM_UI_URLS(),
    .security = ZMK_STUDIO_RPC_HANDLER_UNSECURED,
};

static bool pyuron_dz_rpc_dummy(const zmk_custom_CallRequest *req, pb_callback_t *res) {
    ARG_UNUSED(req);
    ARG_UNUSED(res);
    return false;
}

ZMK_RPC_CUSTOM_SUBSYSTEM(pyuron_dz, &pyuron_dz_meta, pyuron_dz_rpc_dummy);
#endif

ZMK_CUSTOM_SETTING_DEFINE(pyuron_dz_l_setting, PYURON_DZ_SUBSYSTEM_ID, "dz_l",
                          ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32,
                          ZMK_CUSTOM_SETTING_VALUE_INT32(0),
                          ZMK_CUSTOM_SETTING_CONFIDENTIALITY_RPC_PUBLIC,
                          ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE,
                          ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE,
                          ZMK_CUSTOM_SETTING_RANGE_INT32(0, PYURON_DZ_MAX_THRESHOLD));

ZMK_CUSTOM_SETTING_DEFINE(pyuron_dz_r_setting, PYURON_DZ_SUBSYSTEM_ID, "dz_r",
                          ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32,
                          ZMK_CUSTOM_SETTING_VALUE_INT32(0),
                          ZMK_CUSTOM_SETTING_CONFIDENTIALITY_RPC_PUBLIC,
                          ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE,
                          ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE,
                          ZMK_CUSTOM_SETTING_RANGE_INT32(0, PYURON_DZ_MAX_THRESHOLD));

static int32_t dz_thresholds[2] = {0, 0};

static void load_dz_settings_into_ram(void) {
    struct zmk_custom_setting_value val;

    if (zmk_custom_setting_read_by_key(PYURON_DZ_SUBSYSTEM_ID, "dz_l", &val) == 0 &&
        val.type == ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32) {
        dz_thresholds[0] = CLAMP(val.int32_value, 0, PYURON_DZ_MAX_THRESHOLD);
    }

    if (zmk_custom_setting_read_by_key(PYURON_DZ_SUBSYSTEM_ID, "dz_r", &val) == 0 &&
        val.type == ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32) {
        dz_thresholds[1] = CLAMP(val.int32_value, 0, PYURON_DZ_MAX_THRESHOLD);
    }
}

static int pyuron_dz_settings_init_listener(const zmk_event_t *eh) {
    if (as_zmk_custom_settings_initialized(eh) == NULL) {
        return ZMK_EV_EVENT_BUBBLE;
    }
    load_dz_settings_into_ram();
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(pyuron_dz_init_listener, pyuron_dz_settings_init_listener);
ZMK_SUBSCRIPTION(pyuron_dz_init_listener, zmk_custom_settings_initialized);

static int pyuron_dz_setting_changed_listener(const zmk_event_t *eh) {
    const struct zmk_custom_setting_changed *ev = as_zmk_custom_setting_changed(eh);
    if (ev == NULL || ev->setting == NULL || ev->setting->custom_subsystem_id == NULL) {
        return ZMK_EV_EVENT_BUBBLE;
    }
    if (strcmp(ev->setting->custom_subsystem_id, PYURON_DZ_SUBSYSTEM_ID) != 0) {
        return ZMK_EV_EVENT_BUBBLE;
    }
    load_dz_settings_into_ram();
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(pyuron_dz_changed_listener, pyuron_dz_setting_changed_listener);
ZMK_SUBSCRIPTION(pyuron_dz_changed_listener, zmk_custom_setting_changed);

struct pyuron_dz_config {
    uint8_t ball_index;
};

struct pyuron_dz_data {
    int32_t accum_x;
    int32_t accum_y;
    int64_t last_event_ms;
    bool awake;
};

static inline int32_t dz_abs(int32_t v) {
    return v < 0 ? -v : v;
}

static int pyuron_dz_handle_event(const struct device *dev, struct input_event *event,
                                  uint32_t param1, uint32_t param2,
                                  struct zmk_input_processor_state *state) {
    ARG_UNUSED(param1);
    ARG_UNUSED(param2);
    ARG_UNUSED(state);

    if (event->type != INPUT_EV_REL ||
        (event->code != INPUT_REL_X && event->code != INPUT_REL_Y)) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    const struct pyuron_dz_config *cfg = dev->config;
    struct pyuron_dz_data *data = dev->data;
    uint8_t idx = cfg->ball_index < 2 ? cfg->ball_index : 0;
    int32_t threshold = dz_thresholds[idx];

    if (threshold <= 0) {
        data->accum_x = 0;
        data->accum_y = 0;
        data->awake = false;
        return ZMK_INPUT_PROC_CONTINUE;
    }

    int64_t now = k_uptime_get();
    if (now - data->last_event_ms >= PYURON_DZ_IDLE_RESET_MS) {
        data->accum_x = 0;
        data->accum_y = 0;
        data->awake = false;
    }
    data->last_event_ms = now;

    if (data->awake) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    if (event->code == INPUT_REL_X) {
        data->accum_x += event->value;
    } else {
        data->accum_y += event->value;
    }

    int32_t dist = dz_abs(data->accum_x) + dz_abs(data->accum_y);
    if (dist < threshold) {
        return ZMK_INPUT_PROC_STOP;
    }

    data->awake = true;
    data->accum_x = 0;
    data->accum_y = 0;
    return ZMK_INPUT_PROC_CONTINUE;
}

static const struct zmk_input_processor_driver_api pyuron_dz_driver_api = {
    .handle_event = pyuron_dz_handle_event,
};

static int pyuron_dz_init(const struct device *dev) {
    ARG_UNUSED(dev);
    return 0;
}

#define PYURON_DZ_INST(n)                                                                          \
    static const struct pyuron_dz_config pyuron_dz_cfg_##n = {                                     \
        .ball_index = DT_INST_PROP(n, ball_index),                                                 \
    };                                                                                             \
    static struct pyuron_dz_data pyuron_dz_data_##n = {0};                                         \
    DEVICE_DT_INST_DEFINE(n, pyuron_dz_init, NULL, &pyuron_dz_data_##n, &pyuron_dz_cfg_##n,        \
                          POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEFAULT,                        \
                          &pyuron_dz_driver_api);

DT_INST_FOREACH_STATUS_OKAY(PYURON_DZ_INST)
