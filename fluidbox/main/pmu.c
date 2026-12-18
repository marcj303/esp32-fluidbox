#include "pmu.h"

#include "esp_log.h"

#define AXP2101_ADDR 0x34
#define AXP2101_SPEED_HZ 400000

#define REG_STATUS1 0x00
#define STATUS1_VBUS_GOOD (1 << 5)

#define REG_COMMON_CONFIG 0x10
#define COMMON_CONFIG_POWER_OFF (1 << 0)

// Bits 3:2 hold the PWR hold-off time: 0 = 4 s, 1 = 6 s, 2 = 8 s, 3 = 10 s.
#define REG_OFF_ON_LEVEL 0x27
#define OFF_LEVEL_MASK (3 << 2)
#define OFF_LEVEL_SHIFT 2

static const char *TAG = "pmu";

static i2c_master_dev_handle_t s_dev;

static esp_err_t read_reg(uint8_t reg, uint8_t *value)
{
    return i2c_master_transmit_receive(s_dev, &reg, 1, value, 1, 100);
}

static esp_err_t write_reg(uint8_t reg, uint8_t value)
{
    const uint8_t payload[2] = {reg, value};
    return i2c_master_transmit(s_dev, payload, sizeof(payload), 100);
}

esp_err_t pmu_init(i2c_master_bus_handle_t bus)
{
    const i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = AXP2101_ADDR,
        .scl_speed_hz = AXP2101_SPEED_HZ,
    };

    esp_err_t ret = i2c_master_bus_add_device(bus, &cfg, &s_dev);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "AXP2101 not reachable: %s", esp_err_to_name(ret));
        s_dev = NULL;
        return ret;
    }

    uint8_t level = 0;
    ret = read_reg(REG_OFF_ON_LEVEL, &level);
    if (ret == ESP_OK) {
        ret = write_reg(REG_OFF_ON_LEVEL, (uint8_t)(level & ~OFF_LEVEL_MASK));
    }
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "PWR hold-off setup failed: %s", esp_err_to_name(ret));
        i2c_master_bus_rm_device(s_dev);
        s_dev = NULL;
        return ret;
    }

    ESP_LOGI(TAG, "AXP2101 ready, PWR hold-off 4 s (was %d s)",
             4 + 2 * ((level & OFF_LEVEL_MASK) >> OFF_LEVEL_SHIFT));
    return ESP_OK;
}

bool pmu_vbus_present(void)
{
    if (s_dev == NULL) {
        return true;
    }

    uint8_t status = 0;
    if (read_reg(REG_STATUS1, &status) != ESP_OK) {
        return true;
    }
    return (status & STATUS1_VBUS_GOOD) != 0;
}

esp_err_t pmu_power_off(void)
{
    if (s_dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t config = 0;
    esp_err_t ret = read_reg(REG_COMMON_CONFIG, &config);
    if (ret != ESP_OK) {
        return ret;
    }
    return write_reg(REG_COMMON_CONFIG, (uint8_t)(config | COMMON_CONFIG_POWER_OFF));
}
