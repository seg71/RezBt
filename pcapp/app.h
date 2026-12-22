// RezBt companion app: shared declarations.
#pragma once

#ifndef UNICODE
#define UNICODE
#define _UNICODE
#endif
#undef _WIN32_WINNT
#define _WIN32_WINNT 0x0A00
#define COBJMACROS

#include <windows.h>
#include <stdbool.h>
#include <stdint.h>

/* ---- protocol of the dongle's HID interface (firmware: main/usb_device.c) ---- */

#define DONGLE_VID        0x303A
#define DONGLE_PID        0x4006
#define DONGLE_USAGE_PAGE 0xFF52
#define REPORT_ID_COMMAND 1
#define REPORT_ID_STATUS  2
#define MAX_TOYS          4
#define BATTERY_UNKNOWN   0xFF

enum { CMD_VIBRATE = 1, CMD_SCAN, CMD_DISCONNECT, CMD_GAME_MODE, CMD_BOOTLOADER, CMD_USB_MODE };

/* ---- dongles.c ---- */

#define MAX_DONGLES 8

typedef struct {
    uint8_t address[6];
    uint16_t model;
    uint8_t battery; // percent, BATTERY_UNKNOWN until the device reported it
} Toy;

typedef struct {
    HANDLE handle;
    wchar_t path[300];
    wchar_t serial[32];
    USHORT output_size, feature_size;
    bool present; // scratch flag for rescans
    int errors;
    int last_sent; // last strength sent, -1 = none
    DWORD last_send_tick;
    // last status report
    bool status_valid;
    uint8_t fw_major, fw_minor, game_mode, scanning, speed, toy_count;
    Toy toys[MAX_TOYS];
} Dongle;

// All dongle functions must be called with g_dongle_lock held.
extern CRITICAL_SECTION g_dongle_lock;
extern Dongle g_dongles[MAX_DONGLES];
extern int g_dongle_count;

void dongles_init(void);
void dongles_rescan(void);
// The dongle in use: the one chosen in the app, else the first one found. NULL if none is plugged in.
Dongle *dongles_selected(void);
void dongles_vibrate(int strength); // 0-255, to the selected dongle; all others are stopped
void dongles_command(uint8_t command, uint8_t arg0, uint8_t arg1); // to the selected dongle
void dongles_poll_status(void);
const wchar_t *toy_model_name(uint16_t model);

/* ---- audio.c ---- */

#define MAX_AUDIO_APPS 32

void audio_init(void); // once, before anything else in this module
// Capture what the PC plays. `app` is an executable name ("spotify.exe") or
// empty for everything. Restarting with another source is fine.
void audio_start(const wchar_t *app);
void audio_stop(void);
// Loudest RMS level since the previous call, for the whole signal and for the bass.
void audio_read(float *full, float *bass);
const wchar_t *audio_status(void);
// Executables that currently have an audio session.
int audio_list_apps(wchar_t names[MAX_AUDIO_APPS][64]);

/* ---- settings.c ---- */

enum { MODE_MANUAL, MODE_SOUND };
enum { REACT_BASS, REACT_BEATS, REACT_BASS_BEATS, REACT_ALL, REACT_COUNT }; // what the vibration follows

typedef struct {
    int mode;
    int react;
    int intensity;   // 0-100 %: manual strength, upper limit in sound mode
    int sensitivity; // 0-100
    int smoothing;   // 0-100
    int minimum;     // 0-100 %: strength of the quietest sound
    int x, y;
    wchar_t source[64]; // executable name, empty = all system sound
    wchar_t dongle[32]; // serial number of the dongle to use, empty = first one found
} Settings;

extern Settings g_settings;

void settings_load(void);
void settings_save(void);
void settings_remember_device(const wchar_t *address, const wchar_t *model);
