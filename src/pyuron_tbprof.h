#pragma once

#include <stdbool.h>
#include <stdint.h>

struct pyuron_tb_mode_profile {
    uint16_t speed_pct;
    int16_t rotation_degrees;
    bool xy_swap;
    bool x_invert;
    bool y_invert;
    uint8_t axis_snap_mode;
    bool inertia_enabled;
};

/**
 * Reads the saved Cursor (scroll=false) or Scroll (scroll=true) profile
 * for ball_index (0 = L-BALL, 1 = R-BALL). Returns true if valid.
 */
bool pyuron_tbprof_get(uint8_t ball_index, bool scroll, struct pyuron_tb_mode_profile *out);
