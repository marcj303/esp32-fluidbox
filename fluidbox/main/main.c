// FluidBox: a 3D particle fluid that lives inside the case of the board.
//
// Two tasks run in parallel on the two cores. The simulation task on core 1
// reads the IMU and advances the fluid; the render task on core 0 paints the
// most recent published state to the AMOLED. They only meet at a small mutex
// around the published particle snapshot, so neither waits on the other.

#include <stdio.h>

#include "button.h"
#include "config.h"
#include "display.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "imu.h"
#include "pmu.h"
#include "render.h"
#include "sim.h"
#include "touch.h"

#define I2C_PORT I2C_NUM_0
#define I2C_SDA GPIO_NUM_15
#define I2C_SCL GPIO_NUM_14

// The simulation runs as fast as it can and yields a single tick each pass, so
// the idle task on its core still gets scheduled and the watchdog stays fed.
#define SIM_YIELD_TICKS 1
#define BUTTON_PERIOD_MS 25
#define STATS_PERIOD_MS 2000
#define SCREEN_OFF_POLL_MS 50
#define LOG_FLUSH_MS 100

static const char *TAG = "fluidbox";

static i2c_master_bus_handle_t s_i2c_bus;

// Frame and step counters, published by the two tasks and read by the stats
// logger. Plain counters are fine: they are only used for a rate estimate.
static volatile uint32_t s_frames;
static volatile uint32_t s_steps;

// Set by the simulation task, applied to the panel by the render task.
static volatile bool s_screen_on = true;

static esp_err_t i2c_init(void)
{
    const i2c_master_bus_config_t cfg = {
        .i2c_port = I2C_PORT,
        .sda_io_num = I2C_SDA,
        .scl_io_num = I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    return i2c_new_master_bus(&cfg, &s_i2c_bus);
}

static void render_task(void *arg)
{
    (void)arg;

    bool panel_on = true;
    // False after a failed panel command. The panel state is then unknown.
    bool panel_synced = true;

    for (;;) {
        // Panel commands go out between frames, so they never overlap a band
        // transfer.
        const bool screen_on = s_screen_on;
        if (screen_on != panel_on || !panel_synced) {
            panel_on = screen_on;
            const esp_err_t ret = display_sleep(!panel_on);
            panel_synced = (ret == ESP_OK);
            if (!panel_synced) {
                // The next pass sends the command again.
                ESP_LOGE(TAG, "display %s failed: %s", panel_on ? "wake" : "sleep",
                         esp_err_to_name(ret));
                vTaskDelay(pdMS_TO_TICKS(SCREEN_OFF_POLL_MS));
                continue;
            }
            if (panel_on) {
                render_invalidate();
            }
        }

        if (!panel_on) {
            vTaskDelay(pdMS_TO_TICKS(SCREEN_OFF_POLL_MS));
            continue;
        }

        render_frame();
        s_frames++;

        // The panel transfer paces this loop; yielding one tick keeps the idle
        // task fed so the watchdog stays happy.
        vTaskDelay(1);
    }
}

static void sim_task(void *arg)
{
    (void)arg;

    // Straight down the screen until the IMU produces its first sample.
    sim_forces_t forces = {
        .gravity = {0.0f, GRAVITY_GAIN * GRAVITY_MPS2 * PX_PER_METER, 0.0f},
        .omega = {0.0f, 0.0f, 0.0f},
        .alpha = {0.0f, 0.0f, 0.0f},
    };

    int64_t last_us = esp_timer_get_time();
    int64_t last_button_us = last_us;
    int64_t last_active_us = last_us;
    int64_t screen_off_us = 0;
    int64_t power_check_us = 0;
    bool was_touching = false;

    for (;;) {
        const int64_t now = esp_timer_get_time();
        float dt = (float)(now - last_us) * 1e-6f;
        last_us = now;

        // A long stall (logging, flash access) must not turn into a huge step
        // that throws the fluid across the box.
        if (dt > 0.05f) {
            dt = 0.05f;
        } else if (dt < 1e-4f) {
            dt = 1e-4f;
        }

        // The fluid holds still while the screen is dark. The IMU still runs
        // for the wake check.
        imu_read(dt, &forces);
        if (s_screen_on) {
            sim_step(dt, &forces);
            s_steps++;
        }

        if (now - last_button_us >= BUTTON_PERIOD_MS * 1000) {
            last_button_us = now;
            // A press on a dark screen only wakes it.
            // A long PWR hold is the hardware power-off gesture, so only a
            // short press acts.
            if (button_take_press(BUTTON_PWR) == BUTTON_PRESS_SHORT) {
                last_active_us = now;
                if (s_screen_on) {
                    ESP_LOGI(TAG, "PWR pressed, resetting fluid");
                    sim_reset();
                }
            }
            const button_press_t boot = button_take_press(BUTTON_BOOT);
            if (boot != BUTTON_PRESS_NONE) {
                last_active_us = now;
            }
            if (boot == BUTTON_PRESS_SHORT && s_screen_on) {
                const int bands = render_next_band_count();
                sim_dye_split(bands);
                ESP_LOGI(TAG, "BOOT pressed, colour bands %d", bands);
            } else if (boot == BUTTON_PRESS_LONG && s_screen_on) {
                const bool sand = !sim_sand();
                sim_set_sand(sand);
                // Sand starts as a settled pile.
                if (sand) {
                    sim_reset();
                }
                ESP_LOGI(TAG, "BOOT held, material %s", sand ? "sand" : "fluid");
            }

            // A touch on a dark screen only wakes it. The poke holds until the
            // next poll.
            float touch_x, touch_y;
            const bool touching = touch_read(&touch_x, &touch_y);
            if (touching) {
                last_active_us = now;
                if (!was_touching) {
                    ESP_LOGI(TAG, "touch at %.0f,%.0f", (double)touch_x, (double)touch_y);
                }
                forces.poke_x = touch_x;
                forces.poke_y = touch_y;
            }
            forces.poke = touching && s_screen_on;
            was_touching = touching;
        }

        // A hard shake on a dark screen only wakes it, through the motion check
        // below.
        if (imu_take_hard_shake() && s_screen_on) {
            ESP_LOGI(TAG, "hard shake, random hues");
            render_random_hues(esp_random());
        }

        const int64_t motion_us = imu_last_motion_us();
        if (motion_us > last_active_us) {
            last_active_us = motion_us;
        }

        if (IDLE_BLANK_MS > 0) {
            if (s_screen_on && now - last_active_us >= (int64_t)IDLE_BLANK_MS * 1000) {
                ESP_LOGI(TAG, "idle, screen off");
                s_screen_on = false;
                screen_off_us = now;
                power_check_us = now;
            } else if (!s_screen_on && last_active_us > screen_off_us) {
                ESP_LOGI(TAG, "activity, screen on");
                s_screen_on = true;
            } else if (!s_screen_on && AUTO_OFF_MS > 0 &&
                       now - power_check_us >= (int64_t)AUTO_OFF_MS * 1000) {
                // On USB, check again after another AUTO_OFF_MS.
                power_check_us = now;
                if (!pmu_vbus_present()) {
                    ESP_LOGI(TAG, "dark on battery, powering off");
                    vTaskDelay(pdMS_TO_TICKS(LOG_FLUSH_MS));
                    const esp_err_t ret = pmu_power_off();
                    if (ret != ESP_OK) {
                        ESP_LOGE(TAG, "power off failed: %s", esp_err_to_name(ret));
                    }
                }
            }
        }

        // While dark, the loop runs at the button poll rate.
        vTaskDelay(s_screen_on ? SIM_YIELD_TICKS : pdMS_TO_TICKS(BUTTON_PERIOD_MS));
    }
}

static void stats_loop(void)
{
    uint32_t last_frames = 0, last_steps = 0;
    int64_t last_us = esp_timer_get_time();

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(STATS_PERIOD_MS));

        const int64_t now = esp_timer_get_time();
        const float elapsed = (float)(now - last_us) * 1e-6f;
        last_us = now;

        const uint32_t frames = s_frames;
        const uint32_t steps = s_steps;

        sim_stats_t st;
        sim_stats(&st);

        float accel[3];
        imu_raw_accel(accel);

        ESP_LOGI(TAG,
                 "%.1f fps | %.1f steps/s | grid %d dens %d relax %d us | "
                 "rho %.2f/%.2f | speed avg %.0f max %.0f | accel % .2f % .2f % .2f | "
                 "shake peak %.1f | sram %u",
                 (double)((float)(frames - last_frames) / elapsed),
                 (double)((float)(steps - last_steps) / elapsed),
                 st.us_grid, st.us_density, st.us_relax,
                 (double)st.mean_density, (double)st.rest_density,
                 (double)st.mean_speed, (double)st.max_speed,
                 (double)accel[0], (double)accel[1], (double)accel[2],
                 (double)imu_take_peak_shake(),
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));

        // Front band against back band. The fluid settles against the back panel
        // but not against the glass, so these two should differ in exactly the
        // quantity responsible.
        ESP_LOGI(TAG,
                 "  front n=%3d rho %.2f v %6.0f hits %3d push %.3f | "
                 "back n=%3d rho %.2f v %6.0f hits %3d push %.3f | "
                 "clamped %d | pairs %d",
                 st.front_count, (double)st.front_density, (double)st.front_speed,
                 st.front_hits, (double)st.front_push,
                 st.back_count, (double)st.back_density, (double)st.back_speed,
                 st.back_hits, (double)st.back_push, st.clamped, st.pairs);

        last_frames = frames;
        last_steps = steps;
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "FluidBox starting");

    ESP_ERROR_CHECK(i2c_init());
    ESP_ERROR_CHECK(display_init(s_i2c_bus));
    ESP_ERROR_CHECK(display_set_brightness(DISPLAY_BRIGHTNESS));

    // The fluid still works without the IMU, it just falls straight down, so a
    // sensor failure is logged rather than fatal.
    if (imu_init(s_i2c_bus) != ESP_OK) {
        ESP_LOGW(TAG, "continuing without motion input");
    }
    if (button_init(s_i2c_bus) != ESP_OK) {
        ESP_LOGW(TAG, "continuing without the reset button");
    }
#if CONFIG_FLUIDBOX_BOARD_AMOLED_206
    if (pmu_init(s_i2c_bus) != ESP_OK) {
        ESP_LOGW(TAG, "continuing without auto power-off");
    }
#endif
    if (touch_init(s_i2c_bus) != ESP_OK) {
        ESP_LOGW(TAG, "continuing without touch");
    }

    sim_init();
    render_init();

    xTaskCreatePinnedToCore(sim_task, "sim", 4096, NULL, 5, NULL, 1);
    xTaskCreatePinnedToCore(render_task, "render", 4096, NULL, 5, NULL, 0);

    stats_loop();
}
