/*
 * Pyuron Per-Mode Trackball Profiles (Cursor & Scroll)
 *
 * Stores independent Cursor and Scroll settings for both L-BALL (0) and R-BALL (1)
 * via cormoran_custom_settings under subsystem "pyuron_tbprof":
 *   - "prof_l" (BYTES, 12 bytes): [cursor(6B), scroll(6B)] for L-BALL
 *   - "prof_r" (BYTES, 12 bytes): [cursor(6B), scroll(6B)] for R-BALL
 *
 * Each 6-byte mode slot:
 *   [0..1] uint16_le speed_pct (1..1000)
 *   [2..3] int16_le  rotation_degrees (-180..180)
 *   [4]    uint8     flags (bit0: xy_swap, bit1: x_invert, bit2: y_invert, bit3: inertia)
 *   [5]    uint8     axis_snap_mode (0=none, 1=X, 2=Y)
 */

#include <string.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include <cormoran/zmk/custom_settings.h>
#include <zmk/event_manager.h>

#if IS_ENABLED(CONFIG_ZMK_STUDIO_RPC)
#include <zmk/studio/custom.h>
#endif

#include "pyuron_tbprof.h"

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#define PYURON_TBPROF_SUBSYSTEM_ID "pyuron_tbprof"
#define PYURON_TBPROF_BLOB_LEN 12

#define FLAG_XY_SWAP BIT(0)
#define FLAG_X_INVERT BIT(1)
#define FLAG_Y_INVERT BIT(2)
#define FLAG_INERTIA BIT(3)

#if IS_ENABLED(CONFIG_ZMK_STUDIO_RPC)
static struct zmk_rpc_custom_subsystem_meta pyuron_tbprof_meta = {
    ZMK_RPC_CUSTOM_SUBSYSTEM_UI_URLS(),
    .security = ZMK_STUDIO_RPC_HANDLER_UNSECURED,
};

static bool pyuron_tbprof_rpc_dummy(const zmk_custom_CallRequest *req, pb_callback_t *res) {
    ARG_UNUSED(req);
    ARG_UNUSED(res);
    return false;
}

ZMK_RPC_CUSTOM_SUBSYSTEM(pyuron_tbprof, &pyuron_tbprof_meta, pyuron_tbprof_rpc_dummy);
#endif

/* Default L-BALL: cursor(100%, 0deg, x+y inv, snap=0), scroll(6%, 0deg, x+y inv, snap=0) */
ZMK_CUSTOM_SETTING_DEFINE(pyuron_tbprof_l_setting, PYURON_TBPROF_SUBSYSTEM_ID, "prof_l",
                          ZMK_CUSTOM_SETTING_VALUE_TYPE_BYTES,
                          ZMK_CUSTOM_SETTING_VALUE_BYTES(0x64, 0x00, 0x00, 0x00, 0x06, 0x00,
                                                         0x06, 0x00, 0x00, 0x00, 0x06, 0x00),
                          ZMK_CUSTOM_SETTING_CONFIDENTIALITY_RPC_PUBLIC,
                          ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE,
                          ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE,
                          ZMK_CUSTOM_SETTING_NO_CONSTRAINT);

/* Default R-BALL: cursor(100%, 0deg, y inv, snap=0), scroll(6%, 0deg, y inv, snap=0) */
ZMK_CUSTOM_SETTING_DEFINE(pyuron_tbprof_r_setting, PYURON_TBPROF_SUBSYSTEM_ID, "prof_r",
                          ZMK_CUSTOM_SETTING_VALUE_TYPE_BYTES,
                          ZMK_CUSTOM_SETTING_VALUE_BYTES(0x64, 0x00, 0x00, 0x00, 0x04, 0x00,
                                                         0x06, 0x00, 0x00, 0x00, 0x04, 0x00),
                          ZMK_CUSTOM_SETTING_CONFIDENTIALITY_RPC_PUBLIC,
                          ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE,
                          ZMK_CUSTOM_SETTING_PERMISSION_UNSECURE,
                          ZMK_CUSTOM_SETTING_NO_CONSTRAINT);

static uint8_t prof_blobs[2][PYURON_TBPROF_BLOB_LEN] = {
    {0x64, 0x00, 0x00, 0x00, 0x06, 0x00, 0x06, 0x00, 0x00, 0x00, 0x06, 0x00},
    {0x64, 0x00, 0x00, 0x00, 0x04, 0x00, 0x06, 0x00, 0x00, 0x00, 0x04, 0x00},
};

static void load_tbprof_into_ram(void) {
    struct zmk_custom_setting_value val;

    if (zmk_custom_setting_read_by_key(PYURON_TBPROF_SUBSYSTEM_ID, "prof_l", &val) == 0 &&
        val.type == ZMK_CUSTOM_SETTING_VALUE_TYPE_BYTES && val.size >= PYURON_TBPROF_BLOB_LEN) {
        memcpy(prof_blobs[0], val.bytes_value, PYURON_TBPROF_BLOB_LEN);
    }

    if (zmk_custom_setting_read_by_key(PYURON_TBPROF_SUBSYSTEM_ID, "prof_r", &val) == 0 &&
        val.type == ZMK_CUSTOM_SETTING_VALUE_TYPE_BYTES && val.size >= PYURON_TBPROF_BLOB_LEN) {
        memcpy(prof_blobs[1], val.bytes_value, PYURON_TBPROF_BLOB_LEN);
    }
}

bool pyuron_tbprof_get(uint8_t ball_index, bool scroll, struct pyuron_tb_mode_profile *out) {
    if (out == NULL || ball_index >= 2) {
        return false;
    }
    const uint8_t *slot = &prof_blobs[ball_index][scroll ? 6 : 0];
    uint16_t pct = sys_get_le16(&slot[0]);
    int16_t rot = (int16_t)sys_get_le16(&slot[2]);
    uint8_t flags = slot[4];
    uint8_t snap = slot[5];

    out->speed_pct = CLAMP(pct, 1, 1000);
    out->rotation_degrees = CLAMP(rot, -180, 180);
    out->xy_swap = (flags & FLAG_XY_SWAP) != 0;
    out->x_invert = (flags & FLAG_X_INVERT) != 0;
    out->y_invert = (flags & FLAG_Y_INVERT) != 0;
    out->inertia_enabled = scroll && ((flags & FLAG_INERTIA) != 0);
    out->axis_snap_mode = snap <= 2 ? snap : 0;
    return true;
}

static int pyuron_tbprof_init_listener(const zmk_event_t *eh) {
    if (as_zmk_custom_settings_initialized(eh) == NULL) {
        return ZMK_EV_EVENT_BUBBLE;
    }
    load_tbprof_into_ram();
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(pyuron_tbprof_init, pyuron_tbprof_init_listener);
ZMK_SUBSCRIPTION(pyuron_tbprof_init, zmk_custom_settings_initialized);

static int pyuron_tbprof_changed_listener(const zmk_event_t *eh) {
    const struct zmk_custom_setting_changed *ev = as_zmk_custom_setting_changed(eh);
    if (ev == NULL || ev->setting == NULL || ev->setting->custom_subsystem_id == NULL) {
        return ZMK_EV_EVENT_BUBBLE;
    }
    if (strcmp(ev->setting->custom_subsystem_id, PYURON_TBPROF_SUBSYSTEM_ID) != 0) {
        return ZMK_EV_EVENT_BUBBLE;
    }
    load_tbprof_into_ram();
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(pyuron_tbprof_changed, pyuron_tbprof_changed_listener);
ZMK_SUBSCRIPTION(pyuron_tbprof_changed, zmk_custom_setting_changed);
