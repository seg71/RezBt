// RezBt: a Trance Vibrator replacement for Rez (PS2) that drives Amorelie Joy
// toys over BLE. Plugged into a PC it turns into a controller for the bundled
// Windows app instead (see usb_device.c).

#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#include "rezbt.h"
#include "toy_connector.h"

static const char *TAG = "rezbt";

#define BUTTON_GPIO        GPIO_NUM_0 // BOOT button, active low
#define TICK_MS            10
#define LONG_PRESS_MS      1500
#define DOUBLE_CLICK_MS    350
#define FADE_STEP          2          // per tick: full strength fades out in 1.3 s
#define PULSE_SLOW_MS      490
#define PULSE_FAST_MS      140
#define PC_COMMAND_TIMEOUT 2000       // PC app gone: stop vibrating

static volatile uint8_t s_host_speed;
static volatile uint8_t s_host_led;
static volatile bool s_host_fresh;
static volatile uint8_t s_out_speed;
static volatile game_mode_t s_game_mode = GAME_DIRECT;

void rez_host_command(uint8_t speed, uint8_t led)
{
    s_host_speed = speed;
    s_host_led = led & 7;
    s_host_fresh = true;
}

void rez_set_game_mode(game_mode_t mode)
{
    static const uint8_t colors[GAME_MODE_COUNT][3] = {
        {255, 0, 0}, {255, 120, 0}, {255, 255, 255}, {255, 255, 255}};
    static const char *const names[GAME_MODE_COUNT] = {"direct", "fade", "slow pulse", "fast pulse"};

    s_game_mode = mode;
    s_out_speed = 0;
    status_led_flash(colors[mode][0], colors[mode][1], colors[mode][2], mode + 1);
    ESP_LOGI(TAG, "Game mode: %s", names[mode]);
}

game_mode_t rez_game_mode(void)
{
    return s_game_mode;
}

uint8_t rez_output_speed(void)
{
    return s_out_speed;
}

uint8_t rez_led_value(void)
{
    return s_host_led;
}

// Turns what the host asked for into what the toys get, once per tick.
static void update_output(void)
{
    static uint32_t pulse_ms;
    uint8_t out = s_out_speed;
    bool fresh = s_host_fresh;
    s_host_fresh = false;

    if (usb_device_mode() == USB_MODE_PC && s_host_speed && usb_device_ms_since_command() > PC_COMMAND_TIMEOUT) {
        s_host_speed = 0;
        s_host_led = 0;
    }

    switch (s_game_mode) {
    case GAME_FADE:
        if (fresh && s_host_speed > 0) {
            out = s_host_speed;
        } else {
            out = out > FADE_STEP ? out - FADE_STEP : 0;
        }
        break;
    case GAME_PULSE_SLOW:
    case GAME_PULSE_FAST:
        pulse_ms += TICK_MS;
        if (pulse_ms >= (s_game_mode == GAME_PULSE_SLOW ? PULSE_SLOW_MS : PULSE_FAST_MS)) {
            pulse_ms = 0;
            out = out ? 0 : 255;
        }
        break;
    default:
        out = s_host_speed;
        break;
    }

    s_out_speed = out;
    toy_connector_vibrate(out);
}

// BOOT button: click = next game mode, double click = switch USB mode by
// hand, long press = pairing window for additional toys.
static void poll_button(void)
{
    static uint32_t held_ms, released_ms;
    static uint8_t clicks;
    static bool long_fired;

    if (gpio_get_level(BUTTON_GPIO) == 0) {
        held_ms += TICK_MS;
        released_ms = 0;
        if (held_ms >= LONG_PRESS_MS && !long_fired) {
            long_fired = true;
            clicks = 0;
            ESP_LOGI(TAG, "Searching for devices");
            toy_connector_start_scan();
        }
        return;
    }

    if (held_ms >= 3 * TICK_MS && !long_fired) {
        clicks++;
    }
    held_ms = 0;
    long_fired = false;
    if (clicks == 0) {
        return;
    }
    released_ms += TICK_MS;
    if (clicks >= 2) {
        clicks = 0;
        bool to_pc = usb_device_mode() == USB_MODE_PS2;
        status_led_flash(0, to_pc ? 255 : 0, 255, 4);
        usb_device_set_mode(to_pc ? USB_MODE_PC : USB_MODE_PS2);
    } else if (released_ms >= DOUBLE_CLICK_MS) {
        clicks = 0;
        rez_set_game_mode((s_game_mode + 1) % GAME_MODE_COUNT);
    }
}

void app_main(void)
{
    esp_err_t ret = nvs_flash_init(); // the BLE stack keeps its data there
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    gpio_config_t button = {
        .pin_bit_mask = BIT64(BUTTON_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&button));

    status_led_start();
    usb_device_start();
    ESP_ERROR_CHECK(toy_connector_init());

    while (1) {
        poll_button();
        usb_device_poll();
        update_output();
        vTaskDelay(pdMS_TO_TICKS(TICK_MS));
    }
}
