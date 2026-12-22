// Onboard RGB LED of the Waveshare ESP32-S3-Zero.
//
//   blinking            searching for toys
//   steady              toy connected, idle (blue: PS2 mode, turquoise: PC mode)
//   red / green         vibration strength / LED bits sent by the host
//   short flashes       game mode or USB mode changed

#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "led_strip.h"

#include "rezbt.h"
#include "toy_connector.h"

#define LED_GPIO      GPIO_NUM_21
#define FRAME_MS      20
#define BLINK_FRAMES  8

static led_strip_handle_t s_strip;
static volatile uint32_t s_flash; // times << 24 | r << 16 | g << 8 | b

static void show(uint8_t r, uint8_t g, uint8_t b)
{
    led_strip_set_pixel(s_strip, 0, r, g, b);
    led_strip_refresh(s_strip);
}

static void led_task(void *arg)
{
    uint32_t frame = 0;

    while (1) {
        uint32_t flash = s_flash;
        if (flash) {
            s_flash = 0;
            for (uint32_t i = 0; i < flash >> 24; i++) {
                show(0, 0, 0);
                vTaskDelay(pdMS_TO_TICKS(40));
                show(flash >> 16, flash >> 8, flash);
                vTaskDelay(pdMS_TO_TICKS(40));
            }
        }

        bool pc = usb_device_mode() == USB_MODE_PC;
        uint8_t speed = rez_output_speed();
        uint8_t led = rez_led_value();
        bool blink_off = toy_connector_is_scanning() && (frame / BLINK_FRAMES) % 2;

        if (speed || led) {
            show(speed * 3 / 10, led * 30, 0);
        } else if (blink_off) {
            show(0, 0, 0);
        } else if (pc) {
            show(0, 90, 90);
        } else {
            show(0, 0, 150);
        }
        frame++;
        vTaskDelay(pdMS_TO_TICKS(FRAME_MS));
    }
}

void status_led_start(void)
{
    led_strip_config_t strip_config = {
        .strip_gpio_num = LED_GPIO,
        .max_leds = 1,
        .led_model = LED_MODEL_WS2812,
        .color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_RGB,
    };
    led_strip_rmt_config_t rmt_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10 * 1000 * 1000,
    };
    ESP_ERROR_CHECK(led_strip_new_rmt_device(&strip_config, &rmt_config, &s_strip));
    xTaskCreate(led_task, "led", 3072, NULL, 4, NULL);
}

void status_led_flash(uint8_t r, uint8_t g, uint8_t b, uint8_t times)
{
    s_flash = ((uint32_t)times << 24) | ((uint32_t)r << 16) | ((uint32_t)g << 8) | b;
}
