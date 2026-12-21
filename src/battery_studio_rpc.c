/*
 * Pyuron battery levels over ZMK Studio Custom RPC (subsystem "pyuron_batt").
 *
 * The standard Bluetooth Battery Service is only reachable over BLE, so a
 * keymap tool connected over USB cannot read it. This subsystem answers any
 * call with the levels the central (right half) already knows:
 *
 *   payload[0] = 1                 format version
 *   payload[1] = central level     0..100 %
 *   payload[2] = n                 number of split peripherals
 *   payload[3 + i] = peripheral i  0..100 %, 0 = not reported yet
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <pb_encode.h>

#include <zmk/battery.h>
#include <zmk/studio/custom.h>

#if IS_ENABLED(CONFIG_ZMK_SPLIT_BLE_CENTRAL_BATTERY_LEVEL_FETCHING)
#include <zmk/split/central.h>
#define PYURON_BATT_PERIPHERALS CONFIG_ZMK_SPLIT_BLE_CENTRAL_PERIPHERALS
#else
#define PYURON_BATT_PERIPHERALS 0
#endif

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#define PYURON_BATT_FORMAT_VERSION 1

/* Filled by the handler, read by the encoder after it returns (see custom.h). */
static uint8_t batt_payload[3 + PYURON_BATT_PERIPHERALS];

static bool pyuron_batt_encode_payload(pb_ostream_t *stream, const pb_field_t *field,
                                       void *const *arg) {
    ARG_UNUSED(arg);
    if (!pb_encode_tag_for_field(stream, field)) {
        return false;
    }
    return pb_encode_string(stream, batt_payload, sizeof(batt_payload));
}

static struct zmk_rpc_custom_subsystem_meta pyuron_batt_meta = {
    ZMK_RPC_CUSTOM_SUBSYSTEM_UI_URLS(),
    .security = ZMK_STUDIO_RPC_HANDLER_UNSECURED,
};

ZMK_RPC_CUSTOM_SUBSYSTEM(pyuron_batt, &pyuron_batt_meta, pyuron_batt_rpc_handle);

static bool pyuron_batt_rpc_handle(const zmk_custom_CallRequest *req, pb_callback_t *res) {
    ARG_UNUSED(req);

    batt_payload[0] = PYURON_BATT_FORMAT_VERSION;
    batt_payload[1] = zmk_battery_state_of_charge();
    batt_payload[2] = PYURON_BATT_PERIPHERALS;
#if PYURON_BATT_PERIPHERALS > 0
    for (uint8_t i = 0; i < PYURON_BATT_PERIPHERALS; i++) {
        uint8_t level = 0;
        if (zmk_split_central_get_peripheral_battery_level(i, &level) != 0) {
            level = 0;
        }
        batt_payload[3 + i] = level;
    }
#endif

    res->funcs.encode = pyuron_batt_encode_payload;
    res->arg = NULL;
    return true;
}
