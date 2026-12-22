// Finds RezBt dongles (HID) and talks to the selected one.
#include "app.h"
#include <setupapi.h>
#include <hidsdi.h>
#include <hidpi.h>
#include <string.h>
#include <wchar.h>

#define KEEPALIVE_MS 500 // the firmware stops on its own after 2 s of silence
#define MAX_ERRORS   3

CRITICAL_SECTION g_dongle_lock;
Dongle g_dongles[MAX_DONGLES];
int g_dongle_count;

void dongles_init(void)
{
    InitializeCriticalSection(&g_dongle_lock);
}

const wchar_t *toy_model_name(uint16_t model)
{
    switch (model) {
    case 0x4D01: return L"Joy Shimmer";
    case 0x4D02: return L"Joy Move";
    case 0x4D03: return L"Joy Grow";
    case 0x4D04: return L"Joy Shuffle";
    case 0x4D05: return L"Joy Cha-Cha";
    case 0x4D06: return L"Joy Boogie";
    case 0x4D07: return L"Joy Salsa";
    default: return L"Unknown device";
    }
}

static void remove_dongle(int index)
{
    CloseHandle(g_dongles[index].handle);
    memmove(&g_dongles[index], &g_dongles[index + 1], (g_dongle_count - index - 1) * sizeof(Dongle));
    g_dongle_count--;
}

static void add_dongle(const wchar_t *path)
{
    HANDLE handle = CreateFileW(path, GENERIC_READ | GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE, NULL,
                                OPEN_EXISTING, 0, NULL);
    if (handle == INVALID_HANDLE_VALUE) {
        return;
    }
    HIDD_ATTRIBUTES attributes = {.Size = sizeof(attributes)};
    PHIDP_PREPARSED_DATA parsed = NULL;
    HIDP_CAPS caps = {0};
    bool ours = HidD_GetAttributes(handle, &attributes) && attributes.VendorID == DONGLE_VID &&
                attributes.ProductID == DONGLE_PID && HidD_GetPreparsedData(handle, &parsed) &&
                HidP_GetCaps(parsed, &caps) == HIDP_STATUS_SUCCESS && caps.UsagePage == DONGLE_USAGE_PAGE;
    if (parsed) {
        HidD_FreePreparsedData(parsed);
    }
    if (!ours || g_dongle_count == MAX_DONGLES) {
        CloseHandle(handle);
        return;
    }

    Dongle *dongle = &g_dongles[g_dongle_count++];
    memset(dongle, 0, sizeof(*dongle));
    dongle->handle = handle;
    dongle->present = true;
    dongle->last_sent = -1;
    dongle->output_size = caps.OutputReportByteLength;
    dongle->feature_size = caps.FeatureReportByteLength;
    wcsncpy(dongle->path, path, 299);
    if (!HidD_GetSerialNumberString(handle, dongle->serial, sizeof(dongle->serial)) || !dongle->serial[0]) {
        wcscpy(dongle->serial, L"unknown");
    }
}

void dongles_rescan(void)
{
    GUID hid_guid;
    HidD_GetHidGuid(&hid_guid);
    HDEVINFO devices = SetupDiGetClassDevsW(&hid_guid, NULL, NULL, DIGCF_PRESENT | DIGCF_DEVICEINTERFACE);
    if (devices == INVALID_HANDLE_VALUE) {
        return;
    }
    for (int i = 0; i < g_dongle_count; i++) {
        g_dongles[i].present = false;
    }

    SP_DEVICE_INTERFACE_DATA iface = {.cbSize = sizeof(iface)};
    for (DWORD index = 0; SetupDiEnumDeviceInterfaces(devices, NULL, &hid_guid, index, &iface); index++) {
        union {
            SP_DEVICE_INTERFACE_DETAIL_DATA_W detail;
            wchar_t space[400];
        } buffer;
        buffer.detail.cbSize = sizeof(SP_DEVICE_INTERFACE_DETAIL_DATA_W);
        if (!SetupDiGetDeviceInterfaceDetailW(devices, &iface, &buffer.detail, sizeof(buffer), NULL, NULL)) {
            continue;
        }
        const wchar_t *path = buffer.detail.DevicePath;
        wchar_t lower[300];
        wcsncpy(lower, path, 299);
        lower[299] = 0;
        _wcslwr(lower);
        if (!wcsstr(lower, L"vid_303a&pid_4006")) {
            continue;
        }
        bool known = false;
        for (int i = 0; i < g_dongle_count; i++) {
            if (_wcsicmp(g_dongles[i].path, path) == 0) {
                g_dongles[i].present = known = true;
            }
        }
        if (!known) {
            add_dongle(path);
        }
    }
    SetupDiDestroyDeviceInfoList(devices);

    // Unplugged or unresponsive dongles go; the latter are reopened by the next rescan.
    for (int i = g_dongle_count - 1; i >= 0; i--) {
        if (!g_dongles[i].present || g_dongles[i].errors >= MAX_ERRORS) {
            remove_dongle(i);
        }
    }
}

Dongle *dongles_selected(void)
{
    for (int i = 0; i < g_dongle_count; i++) {
        if (wcscmp(g_dongles[i].serial, g_settings.dongle) == 0) {
            return &g_dongles[i];
        }
    }
    return g_dongle_count ? &g_dongles[0] : NULL;
}

static void send_command(Dongle *dongle, uint8_t command, uint8_t arg0, uint8_t arg1)
{
    uint8_t report[64] = {REPORT_ID_COMMAND, command, arg0, arg1};
    if (dongle->output_size < 4 || dongle->output_size > sizeof(report)) {
        return;
    }
    if (HidD_SetOutputReport(dongle->handle, report, dongle->output_size)) {
        dongle->errors = 0;
    } else {
        dongle->errors++;
    }
}

void dongles_command(uint8_t command, uint8_t arg0, uint8_t arg1)
{
    Dongle *dongle = dongles_selected();
    if (dongle) {
        send_command(dongle, command, arg0, arg1);
    }
}

void dongles_vibrate(int strength)
{
    Dongle *selected = dongles_selected();
    DWORD now = GetTickCount();
    for (int i = 0; i < g_dongle_count; i++) {
        Dongle *dongle = &g_dongles[i];
        int value = dongle == selected ? strength : 0;
        bool keepalive = value > 0 && now - dongle->last_send_tick >= KEEPALIVE_MS;
        if (value != dongle->last_sent || keepalive) {
            send_command(dongle, CMD_VIBRATE, (uint8_t)value, 0);
            dongle->last_sent = value;
            dongle->last_send_tick = now;
        }
    }
}

void dongles_poll_status(void)
{
    Dongle *dongle = dongles_selected();
    uint8_t report[64] = {REPORT_ID_STATUS};
    if (!dongle || dongle->feature_size < 10 || dongle->feature_size > sizeof(report)) {
        return;
    }
    if (!HidD_GetFeature(dongle->handle, report, dongle->feature_size)) {
        dongle->errors++;
        return;
    }
    const uint8_t *status = report + 1;
    dongle->errors = 0;
    dongle->status_valid = true;
    dongle->fw_major = status[1];
    dongle->fw_minor = status[2];
    dongle->game_mode = status[4];
    dongle->scanning = status[5];
    dongle->speed = status[6];
    dongle->toy_count = status[8] > MAX_TOYS ? MAX_TOYS : status[8];
    for (int t = 0; t < dongle->toy_count; t++) {
        const uint8_t *entry = status + 9 + t * 8;
        memcpy(dongle->toys[t].address, entry, 6);
        dongle->toys[t].model = (uint16_t)(entry[6] << 8 | entry[7]);
        dongle->toys[t].battery = status[41 + t];
    }
}
