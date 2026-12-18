#pragma once

#include <stdbool.h>

#include "driver/i2c_master.h"
#include "esp_err.h"

// The FT3168 touch controller on the AMOLED-2.06. The AMOLED-1.8 has no touch
// support here.

// Resets the controller and checks that it answers. Returns
// ESP_ERR_NOT_SUPPORTED on the AMOLED-1.8.
esp_err_t touch_init(i2c_master_bus_handle_t bus);

// Reads the first touch point in screen pixels. Returns false when no finger
// is down, the read fails, or touch_init() failed.
bool touch_read(float *x, float *y);
