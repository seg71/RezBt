// RezBt companion app: window, vibration loop and command line.
#include "app.h"
#include <commctrl.h>
#include <math.h>
#include <stdio.h>
#include <wchar.h>

#define TICK_MS        33
#define STATUS_MS      400
#define RESCAN_MS      3000
#define UI_TIMER_MS    200
#define SOURCES_MS     2000 // how often the list of sound sources is refreshed
#define NOISE_FLOOR    0.003f // RMS below this (-50 dB) counts as silence
#define REFERENCE_HALF_LIFE_S 8.0f
#define BEAT_AVERAGE_S    0.4f  // a beat is measured against the level of this long
#define BEAT_THRESHOLD    1.3f  // it has to be this much louder than that
#define BEAT_FULL_SCALE   0.5f  // rise (relative to the loudest passage) that gives full strength
#define BASS_UNDER_BEATS  0.6f  // strength of the bass in the "bass + beats" mode

enum {
    IDC_DONGLE = 100, IDC_SCAN, IDC_DISCONNECT, IDC_MODE_MANUAL, IDC_MODE_SOUND, IDC_SOURCE, IDC_REACT_BASS,
    IDC_REACT_BEATS, IDC_REACT_BASS_BEATS, IDC_REACT_ALL, IDC_INTENSITY, IDC_SENSITIVITY, IDC_SMOOTHING, IDC_MINIMUM, IDC_METER, IDC_START, IDC_STATUS,
    IDC_VALUE_BASE = 200, // + slider id
};

static HWND s_window, s_dongle, s_devices_text, s_state_text, s_source, s_meter, s_start, s_status, s_output_text;
static HFONT s_font, s_font_big;
static int s_dpi = 96;
static bool s_updating_ui;
static bool s_settings_dirty;

// shared with the worker thread
static volatile bool s_active;         // Start pressed
static volatile bool s_quit;
static volatile LONG s_rescan_now = 1;
static volatile LONG s_pending_scan, s_pending_disconnect;
static volatile int s_output;          // strength being sent, 0-255

/* ---- sound to vibration ---- */

static float sensitivity_gain(void)
{
    return powf(2.0f, (g_settings.sensitivity - 50) / 25.0f); // x0.25 .. x4
}

static float smoothing_ms(void)
{
    return 20.0f * powf(50.0f, g_settings.smoothing / 100.0f); // 20 ms .. 1 s
}

typedef struct {
    float reference; // loudest recent level
    float average;   // level of the last few hundred milliseconds
    float loudness;  // 0..1, how loud it is right now
    float beat;      // 0..1, how much it just jumped above the average
} Band;

// The level is measured against the loudest recent passage, so quiet and
// loud sources behave alike. A beat is a sudden rise above the recent average.
static void band_update(Band *band, float input, float seconds)
{
    band->reference *= powf(0.5f, seconds / REFERENCE_HALF_LIFE_S);
    if (input > band->reference) band->reference = input;
    if (band->reference < NOISE_FLOOR * 4) band->reference = NOISE_FLOOR * 4;

    band->loudness = band->beat = 0;
    if (input > NOISE_FLOOR) {
        float relative = input / band->reference;
        band->loudness = relative * relative; // squared: more contrast
        float rise = (input - BEAT_THRESHOLD * band->average) / (BEAT_FULL_SCALE * band->reference);
        band->beat = rise < 0 ? 0 : rise > 1 ? 1 : rise;
    }
    band->average += (input - band->average) * (1.0f - expf(-seconds / BEAT_AVERAGE_S));
}

// Turns the captured sound into a vibration level, 0..1.
static float sound_level(float seconds)
{
    static Band full, bass;
    static float level;
    float full_input, bass_input, target;

    audio_read(&full_input, &bass_input);
    band_update(&full, full_input, seconds);
    band_update(&bass, bass_input, seconds);
    float beat = bass.beat > full.beat ? bass.beat : full.beat;

    switch (g_settings.react) {
    case REACT_BASS:
        target = bass.loudness;
        break;
    case REACT_BEATS:
        target = beat;
        break;
    case REACT_BASS_BEATS: // the bass as a base, beats punch through
        target = bass.loudness * BASS_UNDER_BEATS;
        if (beat > target) target = beat;
        break;
    default:
        target = full.loudness;
        break;
    }
    target *= sensitivity_gain();
    if (target > 1) target = 1;

    if (target > level) {
        level = target; // instant attack, smooth release
    } else {
        level += (target - level) * (1.0f - expf(-seconds * 1000.0f / smoothing_ms()));
    }
    return level;
}

static int compute_output(float seconds)
{
    float maximum = g_settings.intensity / 100.0f;
    float value;

    if (g_settings.mode == MODE_MANUAL) {
        value = maximum;
    } else {
        float level = sound_level(seconds);
        float minimum = g_settings.minimum / 100.0f;
        if (minimum > maximum) minimum = maximum;
        value = level < 0.02f ? 0 : minimum + (maximum - minimum) * level;
    }
    return s_active ? (int)(value * 255.0f + 0.5f) : 0;
}

static DWORD WINAPI worker_thread(void *unused)
{
    DWORD last_status = 0, last_rescan = 0;

    while (!s_quit) {
        DWORD now = GetTickCount();
        int output = compute_output(TICK_MS / 1000.0f);
        s_output = output;

        EnterCriticalSection(&g_dongle_lock);
        if (InterlockedExchange(&s_rescan_now, 0) || now - last_rescan >= RESCAN_MS) {
            dongles_rescan();
            last_rescan = now;
            last_status = 0;
        }
        if (InterlockedExchange(&s_pending_scan, 0)) dongles_command(CMD_SCAN, 0, 0);
        if (InterlockedExchange(&s_pending_disconnect, 0)) dongles_command(CMD_DISCONNECT, 0, 0);
        dongles_vibrate(output);
        if (now - last_status >= STATUS_MS) {
            dongles_poll_status();
            last_status = now;
        }
        LeaveCriticalSection(&g_dongle_lock);
        Sleep(TICK_MS);
    }

    EnterCriticalSection(&g_dongle_lock);
    dongles_vibrate(0);
    LeaveCriticalSection(&g_dongle_lock);
    return 0;
}

/* ---- window ---- */

static int S(int value)
{
    return MulDiv(value, s_dpi, 96);
}

static HWND add_control(const wchar_t *class, const wchar_t *text, DWORD style, int x, int y, int w, int h, int id)
{
    HWND control = CreateWindowExW(0, class, text, WS_CHILD | WS_VISIBLE | style, S(x), S(y), S(w), S(h), s_window,
                                   (HMENU)(INT_PTR)id, GetModuleHandleW(NULL), NULL);
    SendMessageW(control, WM_SETFONT, (WPARAM)s_font, TRUE);
    return control;
}

static void add_slider(const wchar_t *label, int y, int id, int value)
{
    add_control(L"STATIC", label, 0, 14, y + 4, 100, 20, -1);
    HWND slider = add_control(TRACKBAR_CLASSW, L"", WS_TABSTOP | TBS_HORZ | TBS_NOTICKS, 112, y, 290, 28, id);
    SendMessageW(slider, TBM_SETRANGE, TRUE, MAKELPARAM(0, 100));
    SendMessageW(slider, TBM_SETPAGESIZE, 0, 10);
    SendMessageW(slider, TBM_SETPOS, TRUE, value);
    add_control(L"STATIC", L"", SS_RIGHT, 404, y + 4, 62, 20, IDC_VALUE_BASE + id);
}

static void update_slider_labels(void)
{
    wchar_t text[32];
    swprintf(text, 32, L"%d %%", g_settings.intensity);
    SetDlgItemTextW(s_window, IDC_VALUE_BASE + IDC_INTENSITY, text);
    swprintf(text, 32, L"x %.2f", sensitivity_gain());
    SetDlgItemTextW(s_window, IDC_VALUE_BASE + IDC_SENSITIVITY, text);
    swprintf(text, 32, L"%d ms", (int)smoothing_ms());
    SetDlgItemTextW(s_window, IDC_VALUE_BASE + IDC_SMOOTHING, text);
    swprintf(text, 32, L"%d %%", g_settings.minimum);
    SetDlgItemTextW(s_window, IDC_VALUE_BASE + IDC_MINIMUM, text);
}

static void update_enabled_controls(void)
{
    static const int sound_only[] = {IDC_SOURCE, IDC_REACT_BASS, IDC_REACT_BEATS, IDC_REACT_BASS_BEATS, IDC_REACT_ALL,
                                     IDC_SENSITIVITY, IDC_SMOOTHING,
                                     IDC_MINIMUM};
    for (size_t i = 0; i < sizeof(sound_only) / sizeof(sound_only[0]); i++) {
        EnableWindow(GetDlgItem(s_window, sound_only[i]), g_settings.mode == MODE_SOUND);
    }
    SetWindowTextW(s_start, s_active ? L"Stop" : L"Start");
}

// The capture only runs while it is needed.
static void update_capture(void)
{
    static bool running;
    static wchar_t source[64];
    bool wanted = s_active && g_settings.mode == MODE_SOUND;

    if (wanted && (!running || wcscmp(source, g_settings.source) != 0)) {
        wcscpy(source, g_settings.source);
        audio_start(source);
        running = true;
    } else if (!wanted && running) {
        audio_stop();
        running = false;
    }
}

// Lists what is playing sound right now. Called regularly, so the drop-down
// is only rebuilt when the list changed and never while it is open.
static void fill_sources(void)
{
    static wchar_t shown[MAX_AUDIO_APPS + 1][64];
    static int shown_count = -1;
    wchar_t apps[MAX_AUDIO_APPS + 1][64] = {0};
    int count = audio_list_apps(apps);
    int selected = 0;

    for (int i = 0; i < count; i++) {
        if (_wcsicmp(apps[i], g_settings.source) == 0) selected = i + 1;
    }
    if (g_settings.source[0] && selected == 0) { // remembered app that is not playing right now
        wcscpy(apps[count++], g_settings.source);
        selected = count;
    }
    if (count == shown_count && memcmp(apps, shown, count * sizeof(apps[0])) == 0) {
        return;
    }
    if (SendMessageW(s_source, CB_GETDROPPEDSTATE, 0, 0)) {
        return; // try again once the user is done choosing
    }
    memset(shown, 0, sizeof(shown));
    memcpy(shown, apps, count * sizeof(apps[0]));
    shown_count = count;

    s_updating_ui = true;
    SendMessageW(s_source, CB_RESETCONTENT, 0, 0);
    SendMessageW(s_source, CB_ADDSTRING, 0, (LPARAM)L"All system sound");
    for (int i = 0; i < count; i++) {
        SendMessageW(s_source, CB_ADDSTRING, 0, (LPARAM)apps[i]);
    }
    SendMessageW(s_source, CB_SETCURSEL, selected, 0);
    s_updating_ui = false;
}

static void describe_dongle(const Dongle *dongle, wchar_t toys[200], wchar_t state[80])
{
    static const wchar_t *const modes[] = {L"", L", fade mode", L", slow pulse mode", L", fast pulse mode"};
    toys[0] = 0;
    for (int t = 0; t < dongle->toy_count; t++) {
        if (t) wcscat(toys, L", ");
        wcscat(toys, toy_model_name(dongle->toys[t].model));
        if (dongle->toys[t].battery <= 100) {
            wchar_t battery[32];
            swprintf(battery, 32, L" %d %%", dongle->toys[t].battery);
            wcscat(toys, battery);
        }
    }
    if (!dongle->status_valid) {
        wcscpy(state, L"connecting");
        return;
    }
    if (dongle->scanning) {
        wcscat(toys, dongle->toy_count ? L" (searching for more)" : L"searching...");
    } else if (!dongle->toy_count) {
        wcscpy(toys, L"none");
    }
    swprintf(state, 80, L"firmware %d.%d%ls", dongle->fw_major, dongle->fw_minor,
             dongle->game_mode < 4 ? modes[dongle->game_mode] : L"");
}

static void set_text(HWND control, const wchar_t *text)
{
    wchar_t current[200] = L"";
    GetWindowTextW(control, current, 200);
    if (wcscmp(current, text) != 0) {
        SetWindowTextW(control, text);
    }
}

// Keeps the dongle drop-down in step with what is plugged in.
static void refresh_dongle_list(const Dongle *dongles, int count, int selected)
{
    static wchar_t shown[MAX_DONGLES][32];
    static int shown_count = -1;
    bool changed = count != shown_count;

    for (int i = 0; i < count && !changed; i++) {
        changed = wcscmp(shown[i], dongles[i].serial) != 0;
    }
    if (changed) {
        s_updating_ui = true;
        SendMessageW(s_dongle, CB_RESETCONTENT, 0, 0);
        for (int i = 0; i < count; i++) {
            wchar_t name[64];
            swprintf(name, 64, L"RezBt %ls", dongles[i].serial);
            SendMessageW(s_dongle, CB_ADDSTRING, 0, (LPARAM)name);
            wcscpy(shown[i], dongles[i].serial);
        }
        shown_count = count;
        EnableWindow(s_dongle, count > 0);
        s_updating_ui = false;
    }
    if (!SendMessageW(s_dongle, CB_GETDROPPEDSTATE, 0, 0) && SendMessageW(s_dongle, CB_GETCURSEL, 0, 0) != selected) {
        SendMessageW(s_dongle, CB_SETCURSEL, selected, 0);
    }
}

static void refresh_status(void)
{
    Dongle dongles[MAX_DONGLES];
    EnterCriticalSection(&g_dongle_lock);
    int count = g_dongle_count;
    memcpy(dongles, g_dongles, sizeof(dongles));
    Dongle *in_use = dongles_selected();
    int selected = in_use ? (int)(in_use - g_dongles) : -1;
    LeaveCriticalSection(&g_dongle_lock);

    refresh_dongle_list(dongles, count, selected);

    wchar_t devices[200] = L"", state[80] = L"";
    if (selected >= 0) {
        const Dongle *dongle = &dongles[selected];
        describe_dongle(dongle, devices, state);
        for (int t = 0; t < dongle->toy_count; t++) {
            const uint8_t *a = dongle->toys[t].address;
            wchar_t address[20];
            swprintf(address, 20, L"%02X%02X%02X%02X%02X%02X", a[0], a[1], a[2], a[3], a[4], a[5]);
            settings_remember_device(address, toy_model_name(dongle->toys[t].model));
        }
    }
    set_text(s_devices_text, devices);
    set_text(s_state_text, state);
    EnableWindow(GetDlgItem(s_window, IDC_SCAN), selected >= 0);
    EnableWindow(GetDlgItem(s_window, IDC_DISCONNECT), selected >= 0);

    const wchar_t *status = L"";
    if (count == 0) {
        status = L"No RezBt dongle found. Plug one in.";
    } else if (s_active && g_settings.mode == MODE_SOUND) {
        status = audio_status();
    } else if (!s_active) {
        status = L"Press Start to vibrate.";
    }
    set_text(s_status, status);

    int percent = (s_output * 100 + 127) / 255;
    wchar_t text[16];
    swprintf(text, 16, L"%d %%", percent);
    SendMessageW(s_meter, PBM_SETPOS, percent, 0);
    set_text(s_output_text, text);
}

static void on_dongle_chosen(void)
{
    int index = (int)SendMessageW(s_dongle, CB_GETCURSEL, 0, 0);
    EnterCriticalSection(&g_dongle_lock);
    if (index >= 0 && index < g_dongle_count) {
        wcscpy(g_settings.dongle, g_dongles[index].serial);
    }
    LeaveCriticalSection(&g_dongle_lock);
}

static void create_controls(void)
{
    add_control(L"STATIC", L"Dongle", 0, 14, 16, 100, 20, -1);
    s_dongle = add_control(L"COMBOBOX", L"", WS_TABSTOP | WS_VSCROLL | CBS_DROPDOWNLIST, 116, 12, 350, 300, IDC_DONGLE);
    add_control(L"STATIC", L"Devices", 0, 14, 46, 100, 20, -1);
    s_devices_text = add_control(L"STATIC", L"", SS_NOPREFIX, 116, 46, 350, 36, -1); // two lines
    add_control(L"STATIC", L"State", 0, 14, 86, 100, 20, -1);
    s_state_text = add_control(L"STATIC", L"", SS_NOPREFIX | SS_ENDELLIPSIS, 116, 86, 350, 20, -1);
    add_control(L"BUTTON", L"Search for devices", WS_TABSTOP, 116, 114, 140, 26, IDC_SCAN);
    add_control(L"BUTTON", L"Disconnect devices", WS_TABSTOP, 262, 114, 140, 26, IDC_DISCONNECT);

    add_control(L"STATIC", L"Vibration", 0, 14, 156, 100, 20, -1);
    add_control(L"BUTTON", L"Manual", WS_TABSTOP | WS_GROUP | BS_AUTORADIOBUTTON, 116, 154, 80, 22, IDC_MODE_MANUAL);
    add_control(L"BUTTON", L"Follow sound", BS_AUTORADIOBUTTON, 200, 154, 110, 22, IDC_MODE_SOUND);
    add_control(L"STATIC", L"Sound source", WS_GROUP, 14, 188, 100, 20, -1);
    s_source = add_control(L"COMBOBOX", L"", WS_TABSTOP | WS_VSCROLL | CBS_DROPDOWNLIST, 116, 184, 350, 300,
                           IDC_SOURCE);
    add_control(L"STATIC", L"React to", 0, 14, 220, 100, 20, -1);
    add_control(L"BUTTON", L"Bass", WS_TABSTOP | WS_GROUP | BS_AUTORADIOBUTTON, 116, 218, 58, 22, IDC_REACT_BASS);
    add_control(L"BUTTON", L"Beats", BS_AUTORADIOBUTTON, 178, 218, 62, 22, IDC_REACT_BEATS);
    add_control(L"BUTTON", L"Bass + beats", BS_AUTORADIOBUTTON, 244, 218, 104, 22, IDC_REACT_BASS_BEATS);
    add_control(L"BUTTON", L"Everything", BS_AUTORADIOBUTTON, 352, 218, 100, 22, IDC_REACT_ALL);

    add_slider(L"Intensity", 252, IDC_INTENSITY, g_settings.intensity);
    add_slider(L"Sensitivity", 284, IDC_SENSITIVITY, g_settings.sensitivity);
    add_slider(L"Smoothing", 316, IDC_SMOOTHING, g_settings.smoothing);
    add_slider(L"Minimum", 348, IDC_MINIMUM, g_settings.minimum);

    add_control(L"STATIC", L"Output", WS_GROUP, 14, 388, 100, 20, -1);
    s_meter = add_control(PROGRESS_CLASSW, L"", PBS_SMOOTH, 120, 388, 274, 16, IDC_METER);
    s_output_text = add_control(L"STATIC", L"0 %", SS_RIGHT, 404, 388, 62, 20, -1);

    s_start = add_control(L"BUTTON", L"Start", WS_TABSTOP | BS_DEFPUSHBUTTON, 14, 418, 452, 40, IDC_START);
    SendMessageW(s_start, WM_SETFONT, (WPARAM)s_font_big, TRUE);
    s_status = add_control(L"STATIC", L"", SS_NOPREFIX, 14, 468, 452, 20, IDC_STATUS);

    CheckRadioButton(s_window, IDC_MODE_MANUAL, IDC_MODE_SOUND, IDC_MODE_MANUAL + g_settings.mode);
    CheckRadioButton(s_window, IDC_REACT_BASS, IDC_REACT_ALL, IDC_REACT_BASS + g_settings.react);
    fill_sources();
    update_slider_labels();
    update_enabled_controls();
}

static void on_command(int id, int code)
{
    switch (id) {
    case IDC_SCAN:
        InterlockedExchange(&s_pending_scan, 1);
        break;
    case IDC_DISCONNECT:
        InterlockedExchange(&s_pending_disconnect, 1);
        break;
    case IDC_DONGLE:
        if (code != CBN_SELCHANGE || s_updating_ui) {
            return;
        }
        on_dongle_chosen();
        break;
    case IDC_MODE_MANUAL:
    case IDC_MODE_SOUND:
        g_settings.mode = id - IDC_MODE_MANUAL;
        break;
    case IDC_REACT_BASS:
    case IDC_REACT_BEATS:
    case IDC_REACT_BASS_BEATS:
    case IDC_REACT_ALL:
        g_settings.react = id - IDC_REACT_BASS;
        break;
    case IDC_SOURCE:
        if (code == CBN_SELCHANGE && !s_updating_ui) {
            int index = (int)SendMessageW(s_source, CB_GETCURSEL, 0, 0);
            g_settings.source[0] = 0;
            if (index > 0 && SendMessageW(s_source, CB_GETLBTEXTLEN, index, 0) < 64) {
                SendMessageW(s_source, CB_GETLBTEXT, index, (LPARAM)g_settings.source);
            }
        }
        break;
    case IDC_START:
        s_active = !s_active;
        break;
    default:
        return;
    }
    s_settings_dirty = true;
    update_enabled_controls();
    update_capture();
}

static LRESULT CALLBACK window_proc(HWND window, UINT message, WPARAM wparam, LPARAM lparam)
{
    switch (message) {
    case WM_COMMAND:
        on_command(LOWORD(wparam), HIWORD(wparam));
        return 0;

    case WM_HSCROLL: {
        int id = GetDlgCtrlID((HWND)lparam);
        int value = (int)SendMessageW((HWND)lparam, TBM_GETPOS, 0, 0);
        if (id == IDC_INTENSITY) g_settings.intensity = value;
        if (id == IDC_SENSITIVITY) g_settings.sensitivity = value;
        if (id == IDC_SMOOTHING) g_settings.smoothing = value;
        if (id == IDC_MINIMUM) g_settings.minimum = value;
        s_settings_dirty = true;
        update_slider_labels();
        return 0;
    }

    case WM_TIMER: {
        static int ticks;
        refresh_status();
        if (++ticks % (SOURCES_MS / UI_TIMER_MS) == 0) {
            fill_sources();
        }
        return 0;
    }

    case WM_DEVICECHANGE:
        InterlockedExchange(&s_rescan_now, 1);
        return TRUE;

    case WM_CTLCOLORSTATIC:
        SetBkMode((HDC)wparam, TRANSPARENT);
        return (LRESULT)GetSysColorBrush(COLOR_WINDOW);

    case WM_CLOSE: {
        RECT rect;
        if (!IsIconic(window) && GetWindowRect(window, &rect)) {
            g_settings.x = rect.left;
            g_settings.y = rect.top;
        }
        DestroyWindow(window);
        return 0;
    }

    case WM_DESTROY:
        PostQuitMessage(0);
        return 0;
    }
    return DefWindowProcW(window, message, wparam, lparam);
}

static int run_window(void)
{
    HANDLE mutex = CreateMutexW(NULL, TRUE, L"RezBtCompanionApp");
    if (GetLastError() == ERROR_ALREADY_EXISTS) {
        HWND other = FindWindowW(L"RezBtWindow", NULL);
        if (other) SetForegroundWindow(other);
        return 0;
    }

    INITCOMMONCONTROLSEX controls = {sizeof(controls), ICC_BAR_CLASSES | ICC_PROGRESS_CLASS};
    InitCommonControlsEx(&controls);
    CoInitializeEx(NULL, COINIT_APARTMENTTHREADED);

    HDC screen = GetDC(NULL);
    s_dpi = GetDeviceCaps(screen, LOGPIXELSY);
    ReleaseDC(NULL, screen);
    s_font = CreateFontW(-MulDiv(9, s_dpi, 72), 0, 0, 0, FW_NORMAL, 0, 0, 0, DEFAULT_CHARSET, 0, 0, CLEARTYPE_QUALITY,
                         0, L"Segoe UI");
    s_font_big = CreateFontW(-MulDiv(12, s_dpi, 72), 0, 0, 0, FW_SEMIBOLD, 0, 0, 0, DEFAULT_CHARSET, 0, 0,
                             CLEARTYPE_QUALITY, 0, L"Segoe UI");

    WNDCLASSW class = {
        .lpfnWndProc = window_proc,
        .hInstance = GetModuleHandleW(NULL),
        .hCursor = LoadCursorW(NULL, (LPCWSTR)IDC_ARROW),
        .hIcon = LoadIconW(NULL, (LPCWSTR)IDI_APPLICATION),
        .hbrBackground = GetSysColorBrush(COLOR_WINDOW),
        .lpszClassName = L"RezBtWindow",
    };
    RegisterClassW(&class);

    DWORD style = WS_OVERLAPPED | WS_CAPTION | WS_SYSMENU | WS_MINIMIZEBOX;
    RECT rect = {0, 0, S(480), S(500)};
    AdjustWindowRect(&rect, style, FALSE);
    int x = g_settings.x, y = g_settings.y;
    POINT corner = {x, y};
    if (x == CW_USEDEFAULT || !MonitorFromPoint(corner, MONITOR_DEFAULTTONULL)) {
        x = y = CW_USEDEFAULT; // first start, or the monitor is gone
    }
    s_window = CreateWindowExW(0, class.lpszClassName, L"RezBt", style, x, y, rect.right - rect.left,
                               rect.bottom - rect.top, NULL, NULL, class.hInstance, NULL);
    create_controls();
    ShowWindow(s_window, SW_SHOW);
    SetTimer(s_window, 1, UI_TIMER_MS, NULL);

    HANDLE worker = CreateThread(NULL, 0, worker_thread, NULL, 0, NULL);
    MSG message;
    while (GetMessageW(&message, NULL, 0, 0) > 0) {
        if (!IsDialogMessageW(s_window, &message)) {
            TranslateMessage(&message);
            DispatchMessageW(&message);
        }
        if (s_settings_dirty && message.message == WM_TIMER) {
            s_settings_dirty = false;
            settings_save();
        }
    }

    s_active = false;
    s_quit = true;
    WaitForSingleObject(worker, 3000);
    audio_stop();
    settings_save();
    CloseHandle(mutex);
    return 0;
}

/* ---- command line ---- */

static void open_console(void)
{
    DWORD type = GetFileType(GetStdHandle(STD_OUTPUT_HANDLE));
    if (type != FILE_TYPE_DISK && type != FILE_TYPE_PIPE && AttachConsole(ATTACH_PARENT_PROCESS)) {
        freopen("CONOUT$", "w", stdout);
        puts("");
    }
}

static int run_command(int argc, wchar_t **argv)
{
    const wchar_t *command = argv[1];
    open_console();

    if (wcscmp(command, L"--audio") == 0) {
        CoInitializeEx(NULL, COINIT_MULTITHREADED);
        wchar_t apps[MAX_AUDIO_APPS][64];
        int count = audio_list_apps(apps);
        printf("apps playing sound: %d\n", count);
        for (int i = 0; i < count; i++) printf("  %ls\n", apps[i]);
        audio_start(argc > 2 ? argv[2] : L"");
        for (int i = 0; i < 25; i++) {
            float full, bass;
            Sleep(200);
            audio_read(&full, &bass);
            printf("%-40ls full %.4f  bass %.4f\n", audio_status(), full, bass);
            fflush(stdout);
        }
        audio_stop();
        count = audio_list_apps(apps);
        printf("apps playing sound now: %d\n", count);
        for (int i = 0; i < count; i++) printf("  %ls\n", apps[i]);
        return 0;
    }

    EnterCriticalSection(&g_dongle_lock);
    dongles_rescan();
    int result = g_dongle_count ? 0 : 1;
    if (!g_dongle_count) {
        printf("no RezBt dongle found\n");
    } else if (wcscmp(command, L"--list") == 0) {
        dongles_poll_status();
        for (int i = 0; i < g_dongle_count; i++) {
            printf("%s RezBt %ls\n", &g_dongles[i] == dongles_selected() ? "*" : " ", g_dongles[i].serial);
        }
        Dongle *dongle = dongles_selected();
        printf("firmware %d.%d  game mode %d  %s  strength %d  devices %d\n", dongle->fw_major, dongle->fw_minor,
               dongle->game_mode, dongle->scanning ? "searching" : "idle", dongle->speed, dongle->toy_count);
        for (int t = 0; t < dongle->toy_count; t++) {
            const uint8_t *a = dongle->toys[t].address;
            printf("  %ls  %02X:%02X:%02X:%02X:%02X:%02X", toy_model_name(dongle->toys[t].model), a[0], a[1], a[2],
                   a[3], a[4], a[5]);
            if (dongle->toys[t].battery <= 100) {
                printf("  battery %d %%\n", dongle->toys[t].battery);
            } else {
                printf("  battery unknown\n");
            }
        }
    } else if (wcscmp(command, L"--vibrate") == 0 && argc > 2) {
        int percent = _wtoi(argv[2]);
        percent = percent < 0 ? 0 : percent > 100 ? 100 : percent;
        dongles_command(CMD_VIBRATE, (uint8_t)(percent * 255 / 100), 0);
        Sleep(1000);
        dongles_command(CMD_VIBRATE, 0, 0);
    } else if (wcscmp(command, L"--scan") == 0) {
        dongles_command(CMD_SCAN, 0, 0);
    } else if (wcscmp(command, L"--ps2") == 0) {
        dongles_command(CMD_USB_MODE, 0, 0);
    } else if (wcscmp(command, L"--bootloader") == 0) {
        dongles_command(CMD_BOOTLOADER, 0xB0, 0x07);
    } else {
        printf("usage: RezBt.exe [--list | --vibrate 0-100 | --scan | --audio [app.exe] | --ps2 | --bootloader]\n");
        result = 2;
    }
    LeaveCriticalSection(&g_dongle_lock);
    fflush(stdout);
    return result;
}

int WINAPI wWinMain(HINSTANCE instance, HINSTANCE previous, PWSTR command_line, int show)
{
    int argc = 0;
    wchar_t **argv = CommandLineToArgvW(GetCommandLineW(), &argc);

    dongles_init();
    audio_init();
    settings_load();
    if (argv && argc > 1) {
        return run_command(argc, argv);
    }
    return run_window();
}
