/*
 * Pyuron Trackball Gesture Input Processor & Hold-to-Gesture Behavior
 *
 * While holding &ball_gest_L (ball 0) or &ball_gest_R (ball 1), rolling the
 * corresponding trackball is captured (preventing cursor/scroll output) and
 * classified on release into one of 6 gestures:
 *   0: Left
 *   1: Right
 *   2: Down
 *   3: Up
 *   4: Clockwise (CW)
 *   5: Counter-Clockwise (CCW)
 *
 * Exposes live-editable bindings via cormoran_custom_settings ("pyuron_gest"):
 *   - "gest_l" (BYTES, 24B): 6 x uint32_le ZMK HID usage keycodes for L-BALL
 *   - "gest_r" (BYTES, 24B): 6 x uint32_le ZMK HID usage keycodes for R-BALL
 *   - "thresh" (INT32): 10..200 counts minimum travel threshold (default 40)
 *
 * Event-driven only (zero background timers -> 0 uA idle power impact).
 */

#include <string.h>
#include <zephyr/device.h>
#include <zephyr/dt-bindings/input/input-event-codes.h>
#include <zephyr/input/input.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include <cormoran/zmk/custom_settings.h>
#include <drivers/behavior.h>
#include <drivers/input_processor.h>
#include <zmk/behavior.h>
#include <zmk/behavior_queue.h>
#include <zmk/event_manager.h>

#if IS_ENABLED(CONFIG_ZMK_STUDIO_RPC)
#include <zmk/studio/custom.h>
#endif

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#define PYURON_GEST_SUBSYSTEM_ID "pyuron_gest"
#define PYURON_GEST_COUNT 6
#define PYURON_GEST_BLOB_LEN (PYURON_GEST_COUNT * 4)

enum pyuron_gesture_id {
    GEST_LEFT = 0,
    GEST_RIGHT = 1,
    GEST_DOWN = 2,
    GEST_UP = 3,
    GEST_CW = 4,
    GEST_CCW = 5,
};

#if IS_ENABLED(CONFIG_ZMK_STUDIO_RPC)
static struct zmk_rpc_custom_subsystem_meta pyuron_gest_meta = {
    ZMK_RPC_CUSTOM_SUBSYSTEM_UI_URLS(),
    .security = ZMK_STUDIO_RPC_HANDLER_UNSECURED,
};

static bool pyuron_gest_rpc_dummy(const zmk_custom_CallRequest *req, pb_callback_t *res) {
    ARG_UNUSED(req);
    ARG_UNUSED(res);
    return false;
}

ZMK_RPC_CUSTOM_SUBSYSTEM(pyuron_gest, &pyuron_gest_meta, pyuron_gest_rpc_dummy);
#endif

ZMK_CUSTOM_SETTING_DEFINE(pyuron_gest_l_setting, PYURON_GEST_SUBSYSTEM_ID, "gest_l",
                          ZMK_CUSTOM_SETTING_VALUE_TYPE_BYTES,
                          ZMK_CUSTOM_SETTING_VALUE_BYTES(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                                                         0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0),
                          ZMK_CUSTOM_SETTING_CONFIDENTIALITY_RPC_PUBLIC,
                          ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE,
                          ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE,
                          ZMK_CUSTOM_SETTING_NO_CONSTRAINT);

ZMK_CUSTOM_SETTING_DEFINE(pyuron_gest_r_setting, PYURON_GEST_SUBSYSTEM_ID, "gest_r",
                          ZMK_CUSTOM_SETTING_VALUE_TYPE_BYTES,
                          ZMK_CUSTOM_SETTING_VALUE_BYTES(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                                                         0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0),
                          ZMK_CUSTOM_SETTING_CONFIDENTIALITY_RPC_PUBLIC,
                          ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE,
                          ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE,
                          ZMK_CUSTOM_SETTING_NO_CONSTRAINT);

ZMK_CUSTOM_SETTING_DEFINE(pyuron_gest_thresh_setting, PYURON_GEST_SUBSYSTEM_ID, "thresh",
                          ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32,
                          ZMK_CUSTOM_SETTING_VALUE_INT32(40),
                          ZMK_CUSTOM_SETTING_CONFIDENTIALITY_RPC_PUBLIC,
                          ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE,
                          ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE,
                          ZMK_CUSTOM_SETTING_RANGE_INT32(10, 200));

static uint32_t gest_keycodes[2][PYURON_GEST_COUNT] = {{0}, {0}};
static int32_t gest_threshold = 40;

struct gesture_tracker {
    bool active;
    int32_t pos_x;
    int32_t pos_y;
    int32_t path_len;
    int64_t signed_area2;
};

static struct gesture_tracker trackers[2] = {0};

static inline int32_t g_abs32(int32_t v) { return v < 0 ? -v : v; }
static inline int64_t g_abs64(int64_t v) { return v < 0 ? -v : v; }

static void load_gest_settings_into_ram(void) {
    struct zmk_custom_setting_value val;

    if (zmk_custom_setting_read_by_key(PYURON_GEST_SUBSYSTEM_ID, "gest_l", &val) == 0 &&
        val.type == ZMK_CUSTOM_SETTING_VALUE_TYPE_BYTES && val.size >= PYURON_GEST_BLOB_LEN) {
        for (int i = 0; i < PYURON_GEST_COUNT; i++) {
            gest_keycodes[0][i] = sys_get_le32(&val.bytes_value[i * 4]);
        }
    }

    if (zmk_custom_setting_read_by_key(PYURON_GEST_SUBSYSTEM_ID, "gest_r", &val) == 0 &&
        val.type == ZMK_CUSTOM_SETTING_VALUE_TYPE_BYTES && val.size >= PYURON_GEST_BLOB_LEN) {
        for (int i = 0; i < PYURON_GEST_COUNT; i++) {
            gest_keycodes[1][i] = sys_get_le32(&val.bytes_value[i * 4]);
        }
    }

    if (zmk_custom_setting_read_by_key(PYURON_GEST_SUBSYSTEM_ID, "thresh", &val) == 0 &&
        val.type == ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32) {
        gest_threshold = CLAMP(val.int32_value, 10, 200);
    }
}

static int pyuron_gest_init_listener(const zmk_event_t *eh) {
    if (as_zmk_custom_settings_initialized(eh) == NULL) {
        return ZMK_EV_EVENT_BUBBLE;
    }
    load_gest_settings_into_ram();
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(pyuron_gest_init_ev, pyuron_gest_init_listener);
ZMK_SUBSCRIPTION(pyuron_gest_init_ev, zmk_custom_settings_initialized);

static int pyuron_gest_changed_listener(const zmk_event_t *eh) {
    const struct zmk_custom_setting_changed *ev = as_zmk_custom_setting_changed(eh);
    if (ev == NULL || ev->setting == NULL || ev->setting->custom_subsystem_id == NULL) {
        return ZMK_EV_EVENT_BUBBLE;
    }
    if (strcmp(ev->setting->custom_subsystem_id, PYURON_GEST_SUBSYSTEM_ID) != 0) {
        return ZMK_EV_EVENT_BUBBLE;
    }
    load_gest_settings_into_ram();
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(pyuron_gest_changed_ev, pyuron_gest_changed_listener);
ZMK_SUBSCRIPTION(pyuron_gest_changed_ev, zmk_custom_setting_changed);

/* === 1. Gesture Input Processor === */
#define DT_DRV_COMPAT pyuron_input_processor_gesture

struct pyuron_gest_proc_config {
    uint8_t ball_index;
    bool invert_x;
    bool invert_y;
};

static int pyuron_gest_handle_event(const struct device *dev, struct input_event *event,
                                    uint32_t param1, uint32_t param2,
                                    struct zmk_input_processor_state *state) {
    ARG_UNUSED(param1);
    ARG_UNUSED(param2);
    ARG_UNUSED(state);

    if (event->type != INPUT_EV_REL ||
        (event->code != INPUT_REL_X && event->code != INPUT_REL_Y)) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    const struct pyuron_gest_proc_config *cfg = dev->config;
    uint8_t idx = cfg->ball_index < 2 ? cfg->ball_index : 0;
    struct gesture_tracker *tr = &trackers[idx];

    if (!tr->active) {
        return ZMK_INPUT_PROC_CONTINUE;
    }

    int32_t dx = 0;
    int32_t dy = 0;
    if (event->code == INPUT_REL_X) {
        dx = cfg->invert_x ? -event->value : event->value;
    } else {
        dy = cfg->invert_y ? -event->value : event->value;
    }

    int32_t prev_x = tr->pos_x;
    int32_t prev_y = tr->pos_y;
    tr->pos_x += dx;
    tr->pos_y += dy;
    tr->signed_area2 += (int64_t)prev_x * (int64_t)tr->pos_y - (int64_t)prev_y * (int64_t)tr->pos_x;
    tr->path_len += g_abs32(dx) + g_abs32(dy);

    return ZMK_INPUT_PROC_STOP;
}

static const struct zmk_input_processor_driver_api pyuron_gest_proc_api = {
    .handle_event = pyuron_gest_handle_event,
};

static int pyuron_gest_proc_init(const struct device *dev) {
    ARG_UNUSED(dev);
    return 0;
}

#define PYURON_GEST_PROC_INST(n)                                                                   \
    static const struct pyuron_gest_proc_config pyuron_gest_proc_cfg_##n = {                       \
        .ball_index = DT_INST_PROP(n, ball_index),                                                 \
        .invert_x = DT_INST_PROP(n, invert_x),                                                     \
        .invert_y = DT_INST_PROP(n, invert_y),                                                     \
    };                                                                                             \
    DEVICE_DT_INST_DEFINE(n, pyuron_gest_proc_init, NULL, NULL, &pyuron_gest_proc_cfg_##n,         \
                          POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEFAULT,                        \
                          &pyuron_gest_proc_api);

DT_INST_FOREACH_STATUS_OKAY(PYURON_GEST_PROC_INST)

/* === 2. Hold-to-Gesture Behavior === */
#undef DT_DRV_COMPAT
#define DT_DRV_COMPAT pyuron_behavior_ball_gesture

struct pyuron_gest_beh_config {
    uint8_t ball_index;
};

static int classify_gesture(const struct gesture_tracker *tr) {
    int32_t th = gest_threshold;
    if (tr->path_len < th) {
        return -1;
    }

    int32_t abs_x = g_abs32(tr->pos_x);
    int32_t abs_y = g_abs32(tr->pos_y);
    int32_t net_dist = abs_x + abs_y;
    int64_t abs_area = g_abs64(tr->signed_area2);

    /* Circular arc / rotation: significant swept area and curved path */
    int64_t area_thresh = (int64_t)tr->path_len * (int64_t)th / 3;
    if (tr->path_len >= th * 2 && abs_area > area_thresh && net_dist * 4 < tr->path_len * 3) {
        return tr->signed_area2 > 0 ? GEST_CW : GEST_CCW;
    }

    if (abs_x >= abs_y) {
        return tr->pos_x < 0 ? GEST_LEFT : GEST_RIGHT;
    }
    return tr->pos_y > 0 ? GEST_DOWN : GEST_UP;
}

static int on_gest_pressed(struct zmk_behavior_binding *binding,
                           struct zmk_behavior_binding_event event) {
    ARG_UNUSED(event);
    const struct device *dev = zmk_behavior_get_binding(binding->behavior_dev);
    const struct pyuron_gest_beh_config *cfg = dev->config;
    uint8_t idx = cfg->ball_index < 2 ? cfg->ball_index : 0;

    trackers[idx].pos_x = 0;
    trackers[idx].pos_y = 0;
    trackers[idx].path_len = 0;
    trackers[idx].signed_area2 = 0;
    trackers[idx].active = true;
    return ZMK_BEHAVIOR_OPAQUE;
}

static int on_gest_released(struct zmk_behavior_binding *binding,
                            struct zmk_behavior_binding_event event) {
    const struct device *dev = zmk_behavior_get_binding(binding->behavior_dev);
    const struct pyuron_gest_beh_config *cfg = dev->config;
    uint8_t idx = cfg->ball_index < 2 ? cfg->ball_index : 0;

    struct gesture_tracker snapshot = trackers[idx];
    trackers[idx].active = false;
    if (!snapshot.active) {
        return ZMK_BEHAVIOR_OPAQUE;
    }

    int gid = classify_gesture(&snapshot);
    if (gid >= 0 && gid < PYURON_GEST_COUNT) {
        uint32_t kc = gest_keycodes[idx][gid];
        if (kc != 0) {
            struct zmk_behavior_binding kp = {
                .behavior_dev = "key_press",
                .param1 = kc,
                .param2 = 0,
            };
            zmk_behavior_queue_add(&event, kp, true, 25);
            zmk_behavior_queue_add(&event, kp, false, 0);
        }
    }
    return ZMK_BEHAVIOR_OPAQUE;
}

#if IS_ENABLED(CONFIG_ZMK_BEHAVIOR_METADATA)
static const struct behavior_parameter_metadata gest_metadata = {
    .sets_len = 0,
    .sets = NULL,
};
#endif

static const struct behavior_driver_api pyuron_gest_beh_api = {
    .binding_pressed = on_gest_pressed,
    .binding_released = on_gest_released,
#if IS_ENABLED(CONFIG_ZMK_BEHAVIOR_METADATA)
    .parameter_metadata = &gest_metadata,
#endif
};

static int pyuron_gest_beh_init(const struct device *dev) {
    ARG_UNUSED(dev);
    return 0;
}

#define PYURON_GEST_BEH_INST(n)                                                                    \
    static const struct pyuron_gest_beh_config pyuron_gest_beh_cfg_##n = {                         \
        .ball_index = DT_INST_PROP(n, ball_index),                                                 \
    };                                                                                             \
    BEHAVIOR_DT_INST_DEFINE(n, pyuron_gest_beh_init, NULL, NULL, &pyuron_gest_beh_cfg_##n,         \
                            POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEFAULT,                      \
                            &pyuron_gest_beh_api);

DT_INST_FOREACH_STATUS_OKAY(PYURON_GEST_BEH_INST)
