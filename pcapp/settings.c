// Settings live in %APPDATA%\RezBt\settings.ini; the app itself runs from a
// read-only drive.
#include "app.h"
#include <shlobj.h>
#include <stdio.h>

Settings g_settings;
static wchar_t s_path[MAX_PATH];

static int read_int(const wchar_t *key, int fallback, int min, int max)
{
    int value = (int)GetPrivateProfileIntW(L"settings", key, fallback, s_path);
    return value < min ? min : value > max ? max : value;
}

static void write_int(const wchar_t *key, int value)
{
    wchar_t text[16];
    swprintf(text, 16, L"%d", value);
    WritePrivateProfileStringW(L"settings", key, text, s_path);
}

void settings_load(void)
{
    wchar_t dir[MAX_PATH];
    SHGetFolderPathW(NULL, CSIDL_APPDATA, NULL, 0, dir);
    wcscat(dir, L"\\RezBt");
    CreateDirectoryW(dir, NULL);
    swprintf(s_path, MAX_PATH, L"%ls\\settings.ini", dir);

    g_settings.mode = read_int(L"mode", MODE_MANUAL, MODE_MANUAL, MODE_SOUND);
    g_settings.react = read_int(L"react", REACT_BASS_BEATS, 0, REACT_COUNT - 1);
    g_settings.intensity = read_int(L"intensity", 50, 0, 100);
    g_settings.sensitivity = read_int(L"sensitivity", 50, 0, 100);
    g_settings.smoothing = read_int(L"smoothing", 30, 0, 100);
    g_settings.minimum = read_int(L"minimum", 10, 0, 100);
    g_settings.x = (int)GetPrivateProfileIntW(L"settings", L"x", CW_USEDEFAULT, s_path);
    g_settings.y = (int)GetPrivateProfileIntW(L"settings", L"y", CW_USEDEFAULT, s_path);
    GetPrivateProfileStringW(L"settings", L"source", L"", g_settings.source, 64, s_path);
    GetPrivateProfileStringW(L"settings", L"dongle", L"", g_settings.dongle, 32, s_path);
}

void settings_save(void)
{
    write_int(L"mode", g_settings.mode);
    write_int(L"react", g_settings.react);
    write_int(L"intensity", g_settings.intensity);
    write_int(L"sensitivity", g_settings.sensitivity);
    write_int(L"smoothing", g_settings.smoothing);
    write_int(L"minimum", g_settings.minimum);
    write_int(L"x", g_settings.x);
    write_int(L"y", g_settings.y);
    WritePrivateProfileStringW(L"settings", L"source", g_settings.source, s_path);
    WritePrivateProfileStringW(L"settings", L"dongle", g_settings.dongle, s_path);
}

// Keeps a list of the Amorelie devices that were connected so far.
void settings_remember_device(const wchar_t *address, const wchar_t *model)
{
    wchar_t known[64];
    GetPrivateProfileStringW(L"devices", address, L"", known, 64, s_path);
    if (wcscmp(known, model) != 0) {
        WritePrivateProfileStringW(L"devices", address, model, s_path);
    }
}
