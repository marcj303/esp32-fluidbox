#pragma once

#include <stdbool.h>

#include "driver/i2c_master.h"
#include "esp_err.h"

// The AXP2101 power chip, used only to switch the board off.

// Sets the PWR hold-off time to 4 s, the shortest the AXP2101 supports.
esp_err_t pmu_init(i2c_master_bus_handle_t bus);

// True while USB power is present. A failed read also returns true, so a bus
// error never switches the board off.
bool pmu_vbus_present(void);

// Cuts every power rail. A PWR press starts the board again.
esp_err_t pmu_power_off(void);
