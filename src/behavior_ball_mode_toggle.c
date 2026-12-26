/*
 * Pyuron Hold-to-Toggle Trackball Mode Behavior
 *
 * While held, flips the target runtime input processor (L-BALL or R-BALL)
 * between Cursor and Scroll modes using TEMPORARY write mode and applies
 * the saved per-mode profile from pyuron_tbprof (speed, rotation, axis
 * swap/invert, axis snap, and scroll inertia).
 *
 * When released, restores the processor's persistent settings immediately.
 */

#define DT_DRV_COMPAT pyuron_behavior_ball_mode_toggle

#include <string.h>
#include <drivers/behavior.h>
#include <zephyr/device.h>
#include <zephyr/logging/log.h>
#include <zmk/behavior.h>
#include <zmk/pointing/input_processor_runtime.h>

#if IS_ENABLED(CONFIG_PYURON_TRACKBALL_PROFILES)
#include "pyuron_tbprof.h"
#endif

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

struct behavior_ball_mode_config {
    const char *processor_name;
    uint32_t scroll_scale_multiplier;
    uint32_t scroll_scale_divisor;
    uint32_t cursor_scale_multiplier;
    uint32_t cursor_scale_divisor;
};

struct behavior_ball_mode_data {
    const struct device *processor;
    bool is_active;
};

static uint32_t bm_gcd(uint32_t a, uint32_t b) {
    while (b) {
        uint32_t t = a % b;
        a = b;
        b = t;
    }
    return a ? a : 1;
}

static const struct device *resolve_processor(struct behavior_ball_mode_data *data,
                                              const struct behavior_ball_mode_config *cfg) {
    if (!data->processor) {
        data->processor = zmk_input_processor_runtime_find_by_name(cfg->processor_name);
    }
    return data->processor;
}

static int behavior_ball_mode_init(const struct device *dev) {
    struct behavior_ball_mode_data *data = dev->data;
    data->processor = NULL;
    data->is_active = false;
    return 0;
}

static int on_keymap_binding_pressed(struct zmk_behavior_binding *binding,
                                     struct zmk_behavior_binding_event event) {
    ARG_UNUSED(event);
    const struct device *dev = zmk_behavior_get_binding(binding->behavior_dev);
    const struct behavior_ball_mode_config *cfg = dev->config;
    struct behavior_ball_mode_data *data = dev->data;

    const struct device *proc = resolve_processor(data, cfg);
    if (!proc) {
        LOG_ERR("Runtime input processor '%s' not found", cfg->processor_name);
        return -ENODEV;
    }

    struct zmk_input_processor_runtime_config cur;
    if (zmk_input_processor_runtime_get_config(proc, NULL, &cur) < 0) {
        return -EIO;
    }

    bool next_scroll = !cur.xy_to_scroll_enabled;
    const enum zmk_input_processor_runtime_write_mode wm =
        ZMK_INPUT_PROCESSOR_RUNTIME_WRITE_MODE_TEMPORARY;

    zmk_input_processor_runtime_set_xy_to_scroll_enabled(proc, next_scroll, wm);

#if IS_ENABLED(CONFIG_PYURON_TRACKBALL_PROFILES)
    uint8_t ball_idx = (cfg->processor_name[0] == 'R' || cfg->processor_name[0] == 'r') ? 1 : 0;
    struct pyuron_tb_mode_profile prof;
    if (pyuron_tbprof_get(ball_idx, next_scroll, &prof)) {
        uint32_t g = bm_gcd(prof.speed_pct, 100);
        zmk_input_processor_runtime_set_scaling(proc, prof.speed_pct / g, 100 / g, wm);
        zmk_input_processor_runtime_set_rotation(proc, prof.rotation_degrees, wm);
        zmk_input_processor_runtime_set_xy_swap_enabled(proc, prof.xy_swap, wm);
        zmk_input_processor_runtime_set_x_invert(proc, prof.x_invert, wm);
        zmk_input_processor_runtime_set_y_invert(proc, prof.y_invert, wm);
        zmk_input_processor_runtime_set_axis_snap_mode(proc, prof.axis_snap_mode, wm);
        zmk_input_processor_runtime_set_inertia_enabled(proc, prof.inertia_enabled, wm);
        data->is_active = true;
        return ZMK_BEHAVIOR_OPAQUE;
    }
#endif

    if (next_scroll) {
        zmk_input_processor_runtime_set_scaling(proc, cfg->scroll_scale_multiplier,
                                                cfg->scroll_scale_divisor, wm);
    } else {
        zmk_input_processor_runtime_set_scaling(proc, cfg->cursor_scale_multiplier,
                                                cfg->cursor_scale_divisor, wm);
    }

    data->is_active = true;
    return ZMK_BEHAVIOR_OPAQUE;
}

static int on_keymap_binding_released(struct zmk_behavior_binding *binding,
                                      struct zmk_behavior_binding_event event) {
    ARG_UNUSED(event);
    const struct device *dev = zmk_behavior_get_binding(binding->behavior_dev);
    struct behavior_ball_mode_data *data = dev->data;

    if (!data->processor || !data->is_active) {
        return 0;
    }

    zmk_input_processor_runtime_restore_persistent(data->processor);
    data->is_active = false;
    return ZMK_BEHAVIOR_OPAQUE;
}

#if IS_ENABLED(CONFIG_ZMK_BEHAVIOR_METADATA)
static const struct behavior_parameter_metadata metadata = {
    .sets_len = 0,
    .sets = NULL,
};
#endif

static const struct behavior_driver_api behavior_ball_mode_driver_api = {
    .binding_pressed = on_keymap_binding_pressed,
    .binding_released = on_keymap_binding_released,
#if IS_ENABLED(CONFIG_ZMK_BEHAVIOR_METADATA)
    .parameter_metadata = &metadata,
#endif
};

#define BALL_MODE_INST(n)                                                                          \
    static struct behavior_ball_mode_data behavior_ball_mode_data_##n;                             \
    static const struct behavior_ball_mode_config behavior_ball_mode_config_##n = {                \
        .processor_name = DT_INST_PROP(n, processor_name),                                         \
        .scroll_scale_multiplier = DT_INST_PROP(n, scroll_scale_multiplier),                       \
        .scroll_scale_divisor = DT_INST_PROP(n, scroll_scale_divisor),                             \
        .cursor_scale_multiplier = DT_INST_PROP(n, cursor_scale_multiplier),                       \
        .cursor_scale_divisor = DT_INST_PROP(n, cursor_scale_divisor),                             \
    };                                                                                             \
    BEHAVIOR_DT_INST_DEFINE(n, behavior_ball_mode_init, NULL, &behavior_ball_mode_data_##n,        \
                            &behavior_ball_mode_config_##n, POST_KERNEL,                           \
                            CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &behavior_ball_mode_driver_api);

DT_INST_FOREACH_STATUS_OKAY(BALL_MODE_INST)

/* === 1-Param Ball Mode Toggle (for Hold-Tap: param1 = 0 L-BALL / 1 R-BALL) === */
#undef DT_DRV_COMPAT
#define DT_DRV_COMPAT pyuron_behavior_ball_mode_param

static const struct device *bm_param_procs[2];
static bool bm_param_active[2];

static const struct device *bm_param_resolve(uint8_t idx) {
    if (!bm_param_procs[idx]) {
        bm_param_procs[idx] =
            zmk_input_processor_runtime_find_by_name(idx == 1 ? "R-BALL" : "L-BALL");
    }
    return bm_param_procs[idx];
}

static int on_bm_param_pressed(struct zmk_behavior_binding *binding,
                               struct zmk_behavior_binding_event event) {
    ARG_UNUSED(event);
    uint8_t idx = binding->param1 == 1 ? 1 : 0;
    const struct device *proc = bm_param_resolve(idx);
    if (!proc) {
        return -ENODEV;
    }

    struct zmk_input_processor_runtime_config cur;
    if (zmk_input_processor_runtime_get_config(proc, NULL, &cur) < 0) {
        return -EIO;
    }

    bool next_scroll = !cur.xy_to_scroll_enabled;
    const enum zmk_input_processor_runtime_write_mode wm =
        ZMK_INPUT_PROCESSOR_RUNTIME_WRITE_MODE_TEMPORARY;

    zmk_input_processor_runtime_set_xy_to_scroll_enabled(proc, next_scroll, wm);

#if IS_ENABLED(CONFIG_PYURON_TRACKBALL_PROFILES)
    struct pyuron_tb_mode_profile prof;
    if (pyuron_tbprof_get(idx, next_scroll, &prof)) {
        uint32_t g = bm_gcd(prof.speed_pct, 100);
        zmk_input_processor_runtime_set_scaling(proc, prof.speed_pct / g, 100 / g, wm);
        zmk_input_processor_runtime_set_rotation(proc, prof.rotation_degrees, wm);
        zmk_input_processor_runtime_set_xy_swap_enabled(proc, prof.xy_swap, wm);
        zmk_input_processor_runtime_set_x_invert(proc, prof.x_invert, wm);
        zmk_input_processor_runtime_set_y_invert(proc, prof.y_invert, wm);
        zmk_input_processor_runtime_set_axis_snap_mode(proc, prof.axis_snap_mode, wm);
        zmk_input_processor_runtime_set_inertia_enabled(proc, prof.inertia_enabled, wm);
        bm_param_active[idx] = true;
        return ZMK_BEHAVIOR_OPAQUE;
    }
#endif

    if (next_scroll) {
        zmk_input_processor_runtime_set_scaling(proc, 1, 16, wm);
    } else {
        zmk_input_processor_runtime_set_scaling(proc, 1, 1, wm);
    }

    bm_param_active[idx] = true;
    return ZMK_BEHAVIOR_OPAQUE;
}

static int on_bm_param_released(struct zmk_behavior_binding *binding,
                                struct zmk_behavior_binding_event event) {
    ARG_UNUSED(event);
    uint8_t idx = binding->param1 == 1 ? 1 : 0;
    if (!bm_param_procs[idx] || !bm_param_active[idx]) {
        return 0;
    }

    zmk_input_processor_runtime_restore_persistent(bm_param_procs[idx]);
    bm_param_active[idx] = false;
    return ZMK_BEHAVIOR_OPAQUE;
}

#if IS_ENABLED(CONFIG_ZMK_BEHAVIOR_METADATA)
static const struct behavior_parameter_value_metadata bm_param_values[] = {
    {
        .display_name = "L-BALL",
        .type = BEHAVIOR_PARAMETER_VALUE_TYPE_VALUE,
        .value = 0,
    },
    {
        .display_name = "R-BALL",
        .type = BEHAVIOR_PARAMETER_VALUE_TYPE_VALUE,
        .value = 1,
    },
};

static const struct behavior_parameter_metadata_set bm_param_metadata_set = {
    .param1_values = bm_param_values,
    .param1_values_len = ARRAY_SIZE(bm_param_values),
};

static const struct behavior_parameter_metadata bm_param_metadata = {
    .sets_len = 1,
    .sets = &bm_param_metadata_set,
};
#endif

static const struct behavior_driver_api bm_param_driver_api = {
    .binding_pressed = on_bm_param_pressed,
    .binding_released = on_bm_param_released,
#if IS_ENABLED(CONFIG_ZMK_BEHAVIOR_METADATA)
    .parameter_metadata = &bm_param_metadata,
#endif
};

static int bm_param_init(const struct device *dev) {
    ARG_UNUSED(dev);
    bm_param_procs[0] = NULL;
    bm_param_procs[1] = NULL;
    bm_param_active[0] = false;
    bm_param_active[1] = false;
    return 0;
}

#define BALL_MODE_PARAM_INST(n)                                                                    \
    BEHAVIOR_DT_INST_DEFINE(n, bm_param_init, NULL, NULL, NULL, POST_KERNEL,                       \
                            CONFIG_KERNEL_INIT_PRIORITY_DEFAULT, &bm_param_driver_api);

DT_INST_FOREACH_STATUS_OKAY(BALL_MODE_PARAM_INST)
