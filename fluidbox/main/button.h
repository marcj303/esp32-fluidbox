#pragma once

#include <stdbool.h>

#include "driver/i2c_master.h"
#include "esp_err.h"

// The PWR side button. The AMOLED-1.8 reads it through pin 4 of the TCA9554 IO
// expander. The AMOLED-2.06 reads it on GPIO10.
//
// The BOOT button reads on GPIO0 on both boards. GPIO0 is only ever an input.
//
// A long PWR hold is wired straight into the AXP2101 power chip and cuts power
// in hardware, so that behaviour is left alone.

typedef enum {
    BUTTON_PWR,
    BUTTON_BOOT,
    BUTTON_COUNT,
} button_id_t;

typedef enum {
    BUTTON_PRESS_NONE,
    BUTTON_PRESS_SHORT,  // released within SHORT_PRESS_MAX_MS
    BUTTON_PRESS_LONG,   // still held at SHORT_PRESS_MAX_MS
} button_press_t;

// Returns the PWR result. A BOOT failure is logged, and BOOT then never
// reports a press.
esp_err_t button_init(i2c_master_bus_handle_t bus);

// Call periodically. Returns each press exactly once. A long press is returned
// while the button is still held, and its release returns nothing.
button_press_t button_take_press(button_id_t id);
