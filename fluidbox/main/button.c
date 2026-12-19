#include "button.h"

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "sdkconfig.h"

#if CONFIG_FLUIDBOX_BOARD_AMOLED_18
#define EXPANDER_ADDR 0x20
#define EXPANDER_SPEED_HZ 400000
#define EXPANDER_REG_INPUT 0x00
#define EXPANDER_REG_CONFIG 0x03

#define PWR_BIT (1 << 4)  // EXIO4, reads high while the button is held
#else
// SYS_OUT, an inverted copy of the AXP2101 PWRON line. Reads high while the
// button is held. The board has an external pull-up.
#define PWR_GPIO GPIO_NUM_10
#endif

#define BOOT_GPIO GPIO_NUM_0

#define DEBOUNCE_SAMPLES 2
#define SHORT_PRESS_MAX_MS 1500

static const char *TAG = "button";

typedef struct {
    bool stable_state;
    int agree_count;
    int64_t press_started_us;
    bool long_reported;
    bool pending_short_press;
} button_state_t;

static button_state_t s_buttons[BUTTON_COUNT];
static bool s_boot_ready;

#if CONFIG_FLUIDBOX_BOARD_AMOLED_18
static i2c_master_dev_handle_t s_dev;
static uint8_t s_last_raw = 0xFF;

static esp_err_t read_reg(uint8_t reg, uint8_t *value)
{
    return i2c_master_transmit_receive(s_dev, &reg, 1, value, 1, 100);
}

static esp_err_t write_reg(uint8_t reg, uint8_t value)
{
    const uint8_t payload[2] = {reg, value};
    return i2c_master_transmit(s_dev, payload, sizeof(payload), 100);
}

static esp_err_t init_pwr(i2c_master_bus_handle_t bus)
{
    const i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = EXPANDER_ADDR,
        .scl_speed_hz = EXPANDER_SPEED_HZ,
    };

    esp_err_t ret = i2c_master_bus_add_device(bus, &cfg, &s_dev);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "IO expander not reachable: %s", esp_err_to_name(ret));
        return ret;
    }

    // Only force EXIO4 to be an input. The other pins drive the display and SD
    // card resets, so their direction and level are left exactly as found.
    uint8_t config = 0xFF;
    ret = read_reg(EXPANDER_REG_CONFIG, &config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "config read failed: %s", esp_err_to_name(ret));
        return ret;
    }

    if ((config & PWR_BIT) == 0) {
        ret = write_reg(EXPANDER_REG_CONFIG, (uint8_t)(config | PWR_BIT));
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "config write failed: %s", esp_err_to_name(ret));
            return ret;
        }
    }

    uint8_t input = 0;
    read_reg(EXPANDER_REG_INPUT, &input);
    s_last_raw = input;
    ESP_LOGI(TAG, "PWR button ready on EXIO4 (config 0x%02x, input 0x%02x)", config, input);
    return ESP_OK;
}

static bool read_pwr_pressed(bool *pressed)
{
    uint8_t input = 0;
    if (read_reg(EXPANDER_REG_INPUT, &input) != ESP_OK) {
        return false;
    }

    // Silent at the default log level. Raise the "button" tag to debug to see
    // exactly what the expander reports if the button ever stops responding.
    if (input != s_last_raw) {
        ESP_LOGD(TAG, "expander input 0x%02x -> 0x%02x", s_last_raw, input);
        s_last_raw = input;
    }

    *pressed = (input & PWR_BIT) != 0;
    return true;
}
#else
static esp_err_t init_pwr(i2c_master_bus_handle_t bus)
{
    (void)bus;

    const gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << PWR_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    const esp_err_t ret = gpio_config(&cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "GPIO%d config failed: %s", PWR_GPIO, esp_err_to_name(ret));
        return ret;
    }

    ESP_LOGI(TAG, "PWR button ready on GPIO%d (level %d)", PWR_GPIO, gpio_get_level(PWR_GPIO));
    return ESP_OK;
}

static bool read_pwr_pressed(bool *pressed)
{
    *pressed = gpio_get_level(PWR_GPIO) != 0;
    return true;
}
#endif

static void init_boot(void)
{
    // GPIO0 is a strapping pin. The chip samples it only at reset.
    const gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << BOOT_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    const esp_err_t ret = gpio_config(&cfg);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "GPIO%d config failed: %s", BOOT_GPIO, esp_err_to_name(ret));
        return;
    }

    s_boot_ready = true;
    ESP_LOGI(TAG, "BOOT button ready on GPIO%d (level %d)", BOOT_GPIO, gpio_get_level(BOOT_GPIO));
}

esp_err_t button_init(i2c_master_bus_handle_t bus)
{
    init_boot();
    return init_pwr(bus);
}

static bool read_pressed(button_id_t id, bool *pressed)
{
    switch (id) {
    case BUTTON_PWR:
        return read_pwr_pressed(pressed);
    case BUTTON_BOOT:
        if (!s_boot_ready) {
            return false;
        }
        // BOOT pulls GPIO0 low while held.
        *pressed = gpio_get_level(BOOT_GPIO) == 0;
        return true;
    default:
        return false;
    }
}

button_press_t button_take_press(button_id_t id)
{
    if ((unsigned)id >= BUTTON_COUNT) {
        return BUTTON_PRESS_NONE;
    }
    button_state_t *b = &s_buttons[id];

    bool pressed;
    if (!read_pressed(id, &pressed)) {
        return BUTTON_PRESS_NONE;
    }

    if (pressed == b->stable_state) {
        b->agree_count = 0;
    } else if (++b->agree_count >= DEBOUNCE_SAMPLES) {
        b->agree_count = 0;
        b->stable_state = pressed;

        if (pressed) {
            b->press_started_us = esp_timer_get_time();
            b->long_reported = false;
        } else if (!b->long_reported) {
            b->pending_short_press = true;
        }
    }

    if (b->pending_short_press) {
        b->pending_short_press = false;
        return BUTTON_PRESS_SHORT;
    }

    if (b->stable_state && !b->long_reported) {
        const int64_t held_ms = (esp_timer_get_time() - b->press_started_us) / 1000;
        if (held_ms > SHORT_PRESS_MAX_MS) {
            b->long_reported = true;
            return BUTTON_PRESS_LONG;
        }
    }
    return BUTTON_PRESS_NONE;
}
