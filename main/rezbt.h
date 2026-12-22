// Shared declarations of the RezBt firmware modules.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define FW_VERSION_MAJOR 2
#define FW_VERSION_MINOR 0

/* ---- application state (main.c) ---- */

typedef enum {
    GAME_DIRECT,     // keep the last received strength (like the original device)
    GAME_FADE,       // ignore "off" and fade out instead
    GAME_PULSE_SLOW, // ignore the host, pulse on our own
    GAME_PULSE_FAST,
    GAME_MODE_COUNT
} game_mode_t;

// Called by the USB layer for every vibration command of the host.
void rez_host_command(uint8_t speed, uint8_t led);
void rez_set_game_mode(game_mode_t mode);
game_mode_t rez_game_mode(void);
uint8_t rez_output_speed(void); // strength currently sent to the toys (0-255)
uint8_t rez_led_value(void);    // LED bits of the last host command (0-7)

/* ---- USB (usb_device.c) ---- */

typedef enum {
    USB_MODE_PS2, // ASCII Trance Vibrator, as expected by Rez
    USB_MODE_PC,  // RezBt control interface + read-only drive with the Windows app
} usb_mode_t;

void usb_device_start(void);
void usb_device_poll(void); // call regularly from the main loop
usb_mode_t usb_device_mode(void);
void usb_device_set_mode(usb_mode_t mode); // manual override, disables auto detection
uint32_t usb_device_ms_since_command(void);

/* ---- status LED (status_led.c) ---- */

void status_led_start(void);
void status_led_flash(uint8_t r, uint8_t g, uint8_t b, uint8_t times);
