/*
 * Pyuron Runtime Layer LED Indicator
 *
 * Exposes live-editable per-layer RGB LED color & mode settings via
 * cormoran_custom_settings (ZMK Studio Custom RPC) under subsystem "pyuron_led":
 *   - "mode"         (INT32): 0 = OFF (no constant LED), 1 = BLINK on layer change, 2 = SOLID
 *   - "blink_ms"     (INT32): 50..2000 ms blink duration (default 250)
 *   - "layer_colors" (BYTES): up to 16 bytes, each 0..7 (0=off,1=red,2=green,3=yellow,
 *                             4=blue,5=magenta,6=cyan,7=white)
 *
 * Default mode is 1 (blink on layer change only — NO always-on LED).
 */

#include <string.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/led.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <cormoran/zmk/custom_settings.h>
#include <zmk/event_manager.h>
#include <zmk/events/activity_state_changed.h>
#include <zmk/events/layer_state_changed.h>
#include <zmk/keymap.h>

#if IS_ENABLED(CONFIG_ZMK_STUDIO_RPC)
#include <zmk/studio/custom.h>
#endif

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#define PYURON_LED_SUBSYSTEM_ID "pyuron_led"
#define PYURON_LED_MAX_LAYERS 16

enum pyuron_led_mode {
    PYURON_LED_MODE_OFF = 0,
    PYURON_LED_MODE_BLINK = 1,
    PYURON_LED_MODE_SOLID = 2,
};

#define LED_GPIO_NODE_ID DT_COMPAT_GET_ANY_STATUS_OKAY(gpio_leds)

#if DT_NODE_EXISTS(LED_GPIO_NODE_ID) && DT_NODE_EXISTS(DT_ALIAS(led_red)) &&                       \
    DT_NODE_EXISTS(DT_ALIAS(led_green)) && DT_NODE_EXISTS(DT_ALIAS(led_blue))

static const struct device *const led_dev = DEVICE_DT_GET(LED_GPIO_NODE_ID);
static const uint8_t rgb_idx[3] = {
    DT_NODE_CHILD_IDX(DT_ALIAS(led_red)),
    DT_NODE_CHILD_IDX(DT_ALIAS(led_green)),
    DT_NODE_CHILD_IDX(DT_ALIAS(led_blue)),
};

#if IS_ENABLED(CONFIG_ZMK_STUDIO_RPC)
static struct zmk_rpc_custom_subsystem_meta pyuron_led_meta = {
    ZMK_RPC_CUSTOM_SUBSYSTEM_UI_URLS(),
    .security = ZMK_STUDIO_RPC_HANDLER_UNSECURED,
};

static bool pyuron_led_rpc_dummy(const zmk_custom_CallRequest *req, pb_callback_t *res) {
    ARG_UNUSED(req);
    ARG_UNUSED(res);
    return false;
}

ZMK_RPC_CUSTOM_SUBSYSTEM(pyuron_led, &pyuron_led_meta, pyuron_led_rpc_dummy);
#endif

/* Default: mode=1 (blink on layer change — no constant always-on LED) */
ZMK_CUSTOM_SETTING_DEFINE(pyuron_led_mode_setting, PYURON_LED_SUBSYSTEM_ID, "mode",
                          ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32,
                          ZMK_CUSTOM_SETTING_VALUE_INT32(PYURON_LED_MODE_BLINK),
                          ZMK_CUSTOM_SETTING_CONFIDENTIALITY_RPC_PUBLIC,
                          ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE,
                          ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE,
                          ZMK_CUSTOM_SETTING_RANGE_INT32(0, 2));

ZMK_CUSTOM_SETTING_DEFINE(pyuron_led_blink_ms_setting, PYURON_LED_SUBSYSTEM_ID, "blink_ms",
                          ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32,
                          ZMK_CUSTOM_SETTING_VALUE_INT32(250),
                          ZMK_CUSTOM_SETTING_CONFIDENTIALITY_RPC_PUBLIC,
                          ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE,
                          ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE,
                          ZMK_CUSTOM_SETTING_RANGE_INT32(50, 2000));

/* Default layer colors: L0=OFF(0), L1=Red(1), L2=Green(2), L3=Yellow(3),
 * L4=Blue(4), L5=Magenta(5), L6=Cyan(6), L7=White(7) */
ZMK_CUSTOM_SETTING_DEFINE(pyuron_led_colors_setting, PYURON_LED_SUBSYSTEM_ID, "layer_colors",
                          ZMK_CUSTOM_SETTING_VALUE_TYPE_BYTES,
                          ZMK_CUSTOM_SETTING_VALUE_BYTES(0, 1, 2, 3, 4, 5, 6, 7),
                          ZMK_CUSTOM_SETTING_CONFIDENTIALITY_RPC_PUBLIC,
                          ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE,
                          ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE,
                          ZMK_CUSTOM_SETTING_NO_CONSTRAINT);

static int32_t current_mode = PYURON_LED_MODE_BLINK;
static int32_t current_blink_ms = 250;
static uint8_t layer_colors[PYURON_LED_MAX_LAYERS] = {0, 1, 2, 3, 4, 5, 6, 7};
static uint8_t last_layer_idx = 0;
static bool settings_ready = false;

static struct k_work_delayable blink_off_work;

static void apply_rgb_color(uint8_t color) {
    if (!device_is_ready(led_dev)) {
        return;
    }
    uint8_t masked = color & 0x07;
    for (uint8_t pos = 0; pos < 3; pos++) {
        if (masked & BIT(pos)) {
            led_on(led_dev, rgb_idx[pos]);
        } else {
            led_off(led_dev, rgb_idx[pos]);
        }
    }
}

static uint8_t get_layer_color(uint8_t layer_idx) {
    if (layer_idx >= PYURON_LED_MAX_LAYERS) {
        return 0;
    }
    return layer_colors[layer_idx] & 0x07;
}

static void blink_off_work_handler(struct k_work *work) {
    ARG_UNUSED(work);
    if (current_mode == PYURON_LED_MODE_SOLID) {
        apply_rgb_color(get_layer_color(zmk_keymap_highest_layer_active()));
    } else {
        apply_rgb_color(0);
    }
}

static void trigger_color_feedback(uint8_t color) {
    k_work_cancel_delayable(&blink_off_work);
    if (current_mode == PYURON_LED_MODE_OFF) {
        apply_rgb_color(0);
        return;
    }
    if (current_mode == PYURON_LED_MODE_SOLID) {
        apply_rgb_color(color);
        return;
    }
    /* PYURON_LED_MODE_BLINK: flash briefly, then turn completely OFF */
    if (color == 0) {
        apply_rgb_color(0);
        return;
    }
    apply_rgb_color(color);
    int32_t ms = CLAMP(current_blink_ms, 50, 2000);
    k_work_reschedule(&blink_off_work, K_MSEC(ms));
}

static void load_settings_into_ram(uint8_t *changed_preview_color) {
    struct zmk_custom_setting_value val;

    if (zmk_custom_setting_read_by_key(PYURON_LED_SUBSYSTEM_ID, "mode", &val) == 0 &&
        val.type == ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32) {
        current_mode = CLAMP(val.int32_value, 0, 2);
    }

    if (zmk_custom_setting_read_by_key(PYURON_LED_SUBSYSTEM_ID, "blink_ms", &val) == 0 &&
        val.type == ZMK_CUSTOM_SETTING_VALUE_TYPE_INT32) {
        current_blink_ms = CLAMP(val.int32_value, 50, 2000);
    }

    if (zmk_custom_setting_read_by_key(PYURON_LED_SUBSYSTEM_ID, "layer_colors", &val) == 0 &&
        val.type == ZMK_CUSTOM_SETTING_VALUE_TYPE_BYTES && val.size > 0) {
        size_t n = MIN(val.size, (size_t)PYURON_LED_MAX_LAYERS);
        for (size_t i = 0; i < n; i++) {
            uint8_t next = val.bytes_value[i] & 0x07;
            if (changed_preview_color && next != layer_colors[i]) {
                *changed_preview_color = next;
            }
            layer_colors[i] = next;
        }
    }
}

static int pyuron_led_settings_init_listener(const zmk_event_t *eh) {
    if (as_zmk_custom_settings_initialized(eh) == NULL) {
        return ZMK_EV_EVENT_BUBBLE;
    }
    k_work_init_delayable(&blink_off_work, blink_off_work_handler);
    load_settings_into_ram(NULL);
    settings_ready = true;
    last_layer_idx = zmk_keymap_highest_layer_active();

    if (current_mode == PYURON_LED_MODE_SOLID) {
        apply_rgb_color(get_layer_color(last_layer_idx));
    } else {
        apply_rgb_color(0);
    }
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(pyuron_led_init_listener, pyuron_led_settings_init_listener);
ZMK_SUBSCRIPTION(pyuron_led_init_listener, zmk_custom_settings_initialized);

static int pyuron_led_setting_changed_listener(const zmk_event_t *eh) {
    const struct zmk_custom_setting_changed *ev = as_zmk_custom_setting_changed(eh);
    if (ev == NULL || ev->setting == NULL || ev->setting->custom_subsystem_id == NULL) {
        return ZMK_EV_EVENT_BUBBLE;
    }
    if (strcmp(ev->setting->custom_subsystem_id, PYURON_LED_SUBSYSTEM_ID) != 0) {
        return ZMK_EV_EVENT_BUBBLE;
    }

    uint8_t preview_color = 0xFF;
    load_settings_into_ram(&preview_color);

    if (!settings_ready) {
        return ZMK_EV_EVENT_BUBBLE;
    }

    uint8_t active = zmk_keymap_highest_layer_active();
    if (current_mode == PYURON_LED_MODE_OFF) {
        k_work_cancel_delayable(&blink_off_work);
        apply_rgb_color(0);
    } else if (current_mode == PYURON_LED_MODE_SOLID) {
        k_work_cancel_delayable(&blink_off_work);
        apply_rgb_color(get_layer_color(active));
    } else {
        /* Preview the edited color briefly so the user sees it live on the keyboard */
        uint8_t color_to_show = (preview_color != 0xFF) ? preview_color : get_layer_color(active);
        trigger_color_feedback(color_to_show);
    }

    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(pyuron_led_changed_listener, pyuron_led_setting_changed_listener);
ZMK_SUBSCRIPTION(pyuron_led_changed_listener, zmk_custom_setting_changed);

static int pyuron_led_layer_listener(const zmk_event_t *eh) {
    if (!settings_ready || as_zmk_layer_state_changed(eh) == NULL) {
        return ZMK_EV_EVENT_BUBBLE;
    }

    uint8_t idx = zmk_keymap_highest_layer_active();
    if (idx != last_layer_idx) {
        last_layer_idx = idx;
        trigger_color_feedback(get_layer_color(idx));
    }
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(pyuron_led_layer_state_listener, pyuron_led_layer_listener);
ZMK_SUBSCRIPTION(pyuron_led_layer_state_listener, zmk_layer_state_changed);

static int pyuron_led_activity_listener(const zmk_event_t *eh) {
    const struct zmk_activity_state_changed *ev = as_zmk_activity_state_changed(eh);
    if (ev != NULL && ev->state == ZMK_ACTIVITY_SLEEP) {
        k_work_cancel_delayable(&blink_off_work);
        apply_rgb_color(0);
    }
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(pyuron_led_activity_state_listener, pyuron_led_activity_listener);
ZMK_SUBSCRIPTION(pyuron_led_activity_state_listener, zmk_activity_state_changed);

#endif
