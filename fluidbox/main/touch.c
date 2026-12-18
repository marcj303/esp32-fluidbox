#include "touch.h"

#include "sdkconfig.h"

#if CONFIG_FLUIDBOX_BOARD_AMOLED_206

#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define FT3168_ADDR 0x38
#define FT3168_SPEED_HZ 100000
#define TOUCH_RST GPIO_NUM_9

// Followed by X1 high, X1 low, Y1 high, Y1 low. The high bytes carry 4 bits.
#define REG_FINGER_NUM 0x02
#define REG_ID 0xA0
#define REG_POWER_MODE 0xA5
#define POWER_MODE_MONITOR 0x01

// Reset pulse timing from the vendor FT3x68 driver.
#define RST_HIGH_MS 1
#define RST_LOW_MS 20
#define RST_READY_MS 50

static const char *TAG = "touch";

static i2c_master_dev_handle_t s_dev;

static esp_err_t read_regs(uint8_t reg, uint8_t *buf, size_t len)
{
    return i2c_master_transmit_receive(s_dev, &reg, 1, buf, len, 100);
}

static esp_err_t write_reg(uint8_t reg, uint8_t value)
{
    const uint8_t payload[2] = {reg, value};
    return i2c_master_transmit(s_dev, payload, sizeof(payload), 100);
}

static esp_err_t reset_controller(void)
{
    const gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << TOUCH_RST,
        .mode = GPIO_MODE_OUTPUT,
    };
    esp_err_t ret = gpio_set_level(TOUCH_RST, 1);
    if (ret == ESP_OK) {
        ret = gpio_config(&cfg);
    }
    if (ret != ESP_OK) {
        return ret;
    }

    vTaskDelay(pdMS_TO_TICKS(RST_HIGH_MS));
    gpio_set_level(TOUCH_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(RST_LOW_MS));
    gpio_set_level(TOUCH_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(RST_READY_MS));
    return ESP_OK;
}

esp_err_t touch_init(i2c_master_bus_handle_t bus)
{
    esp_err_t ret = reset_controller();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "reset pin setup failed: %s", esp_err_to_name(ret));
        return ret;
    }

    const i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = FT3168_ADDR,
        .scl_speed_hz = FT3168_SPEED_HZ,
    };
    ret = i2c_master_bus_add_device(bus, &cfg, &s_dev);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "FT3168 not reachable: %s", esp_err_to_name(ret));
        s_dev = NULL;
        return ret;
    }

    uint8_t id = 0;
    ret = read_regs(REG_ID, &id, 1);
    if (ret == ESP_OK) {
        ret = write_reg(REG_POWER_MODE, POWER_MODE_MONITOR);
    }
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "FT3168 setup failed: %s", esp_err_to_name(ret));
        i2c_master_bus_rm_device(s_dev);
        s_dev = NULL;
        return ret;
    }

    ESP_LOGI(TAG, "FT3168 ready, ID 0x%02x", id);
    return ESP_OK;
}

bool touch_read(float *x, float *y)
{
    if (s_dev == NULL) {
        return false;
    }

    uint8_t buf[5];
    if (read_regs(REG_FINGER_NUM, buf, sizeof(buf)) != ESP_OK) {
        return false;
    }

    // The controller reports 1 or 2 fingers. Other counts are not valid.
    if (buf[0] != 1 && buf[0] != 2) {
        return false;
    }

    *x = (float)(((buf[1] & 0x0F) << 8) | buf[2]);
    *y = (float)(((buf[3] & 0x0F) << 8) | buf[4]);
    return true;
}

#else

esp_err_t touch_init(i2c_master_bus_handle_t bus)
{
    (void)bus;
    return ESP_ERR_NOT_SUPPORTED;
}

bool touch_read(float *x, float *y)
{
    (void)x;
    (void)y;
    return false;
}

#endif
