/*
 * Pyuron Stuck Modifier Guard
 *
 * ZMK tracks explicit modifiers with a reference counter (explicit_modifier_counts[8])
 * and implicit modifiers (e.g. LC(C)) separately. If a split peripheral BLE release
 * packet is dropped or a macro/combo is interrupted, a modifier bit (such as Ctrl)
 * can stay stuck non-zero on both USB and Bluetooth hosts.
 *
 * This guard watches keyboard activity. If any modifier remains active after
 * PYURON_STUCK_MOD_TIMEOUT_MS of no key events (or upon entering IDLE/SLEEP),
 * it drains all explicit/implicit modifier counts and sends a clean HID report.
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <zmk/endpoints.h>
#include <zmk/event_manager.h>
#include <zmk/events/activity_state_changed.h>
#include <zmk/events/keycode_state_changed.h>
#include <zmk/events/position_state_changed.h>
#include <zmk/hid.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#define PYURON_STUCK_MOD_TIMEOUT_MS 10000

static struct k_work_delayable stuck_mod_work;

static void clear_stuck_modifiers(void) {
    struct zmk_hid_keyboard_report *rep = zmk_hid_get_keyboard_report();
    if (rep == NULL) {
        return;
    }

    if (rep->body.modifiers == 0 && zmk_hid_get_explicit_mods() == 0) {
        return;
    }

    LOG_WRN("Clearing stuck HID modifiers (report=0x%02x, explicit=0x%02x)",
            rep->body.modifiers, zmk_hid_get_explicit_mods());

    for (uint8_t m = 0; m < 8; m++) {
        for (int guard = 0; guard < 16; guard++) {
            if (zmk_hid_unregister_mod(m) < 0) {
                break;
            }
        }
    }
    zmk_hid_implicit_modifiers_release();
    zmk_hid_masked_modifiers_clear();
    zmk_endpoints_send_report(HID_USAGE_KEY);
}

static void stuck_mod_work_handler(struct k_work *work) {
    ARG_UNUSED(work);
    clear_stuck_modifiers();
}

static int stuck_mod_event_listener(const zmk_event_t *eh) {
    const struct zmk_activity_state_changed *act = as_zmk_activity_state_changed(eh);
    if (act != NULL) {
        if (act->state != ZMK_ACTIVITY_ACTIVE) {
            k_work_cancel_delayable(&stuck_mod_work);
            clear_stuck_modifiers();
        }
        return ZMK_EV_EVENT_BUBBLE;
    }

    if (as_zmk_position_state_changed(eh) != NULL || as_zmk_keycode_state_changed(eh) != NULL) {
        k_work_reschedule(&stuck_mod_work, K_MSEC(PYURON_STUCK_MOD_TIMEOUT_MS));
    }

    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(pyuron_stuck_mod_guard, stuck_mod_event_listener);
ZMK_SUBSCRIPTION(pyuron_stuck_mod_guard, zmk_position_state_changed);
ZMK_SUBSCRIPTION(pyuron_stuck_mod_guard, zmk_keycode_state_changed);
ZMK_SUBSCRIPTION(pyuron_stuck_mod_guard, zmk_activity_state_changed);

static int stuck_mod_guard_init(void) {
    k_work_init_delayable(&stuck_mod_work, stuck_mod_work_handler);
    return 0;
}

SYS_INIT(stuck_mod_guard_init, APPLICATION, CONFIG_KERNEL_INIT_PRIORITY_DEFAULT);
