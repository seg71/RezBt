// Captures what the PC is playing (WASAPI loopback) and measures how loud it
// is. Either the whole output device or, on Windows 10 2004 and later, the
// sound of a single application.
#include "app.h"
#include <initguid.h>
#include <audioclient.h>
#include <audiopolicy.h>
#include <mmdeviceapi.h>
#include <math.h>
#include <tlhelp32.h>
#include <wchar.h>

DEFINE_GUID(IID_AgileObject, 0x94ea2b94, 0xe9cc, 0x49e0, 0xc0, 0xff, 0xee, 0x64, 0xca, 0x8f, 0x5b, 0x90);
DEFINE_GUID(SUBTYPE_IeeeFloat, 0x00000003, 0x0000, 0x0010, 0x80, 0x00, 0x00, 0xaa, 0x00, 0x38, 0x9b, 0x71);

#define BASS_CUTOFF_HZ 150.0
#define RETRY_MS       1000
#define DEVICE_CHECK_MS 2000

// audioclientactivationparams.h is missing from some SDKs
typedef struct {
    int activation_type; // 1 = process loopback
    DWORD process_id;
    int loopback_mode;   // 0 = include the process tree
} ProcessLoopbackParams;

typedef HRESULT(WINAPI *ActivateAsyncFn)(LPCWSTR, REFIID, PROPVARIANT *, IActivateAudioInterfaceCompletionHandler *,
                                         IActivateAudioInterfaceAsyncOperation **);

static CRITICAL_SECTION s_lock;
static HANDLE s_thread, s_stop_event;
static wchar_t s_app[64];
static wchar_t s_status[160] = L"";
static float s_peak_full, s_peak_bass;

static void set_status(const wchar_t *format, ...)
{
    wchar_t text[160];
    va_list args;
    va_start(args, format);
    vswprintf(text, 160, format, args);
    va_end(args);
    EnterCriticalSection(&s_lock);
    wcscpy(s_status, text);
    LeaveCriticalSection(&s_lock);
}

/* ---- finding applications ---- */

static bool process_name(DWORD pid, wchar_t name[64], DWORD *parent)
{
    bool found = false;
    HANDLE snapshot = CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS, 0);
    PROCESSENTRY32W entry = {.dwSize = sizeof(entry)};
    if (snapshot == INVALID_HANDLE_VALUE) {
        return false;
    }
    for (BOOL more = Process32FirstW(snapshot, &entry); more; more = Process32NextW(snapshot, &entry)) {
        if (entry.th32ProcessID == pid) {
            wcsncpy(name, entry.szExeFile, 63);
            name[63] = 0;
            if (parent) {
                *parent = entry.th32ParentProcessID;
            }
            found = true;
            break;
        }
    }
    CloseHandle(snapshot);
    return found;
}

// Calls `visit` with the process id of every audio session on the default output.
static void for_each_session(bool (*visit)(DWORD pid, void *context), void *context)
{
    IMMDeviceEnumerator *enumerator = NULL;
    IMMDevice *device = NULL;
    IAudioSessionManager2 *manager = NULL;
    IAudioSessionEnumerator *sessions = NULL;
    int count = 0;

    if (SUCCEEDED(CoCreateInstance(&CLSID_MMDeviceEnumerator, NULL, CLSCTX_ALL, &IID_IMMDeviceEnumerator,
                                   (void **)&enumerator)) &&
        SUCCEEDED(IMMDeviceEnumerator_GetDefaultAudioEndpoint(enumerator, eRender, eConsole, &device)) &&
        SUCCEEDED(IMMDevice_Activate(device, &IID_IAudioSessionManager2, CLSCTX_ALL, NULL, (void **)&manager)) &&
        SUCCEEDED(IAudioSessionManager2_GetSessionEnumerator(manager, &sessions)) &&
        SUCCEEDED(IAudioSessionEnumerator_GetCount(sessions, &count))) {
        bool go_on = true;
        for (int i = 0; i < count && go_on; i++) {
            IAudioSessionControl *control = NULL;
            IAudioSessionControl2 *control2 = NULL;
            DWORD pid = 0;
            if (SUCCEEDED(IAudioSessionEnumerator_GetSession(sessions, i, &control)) &&
                SUCCEEDED(IAudioSessionControl_QueryInterface(control, &IID_IAudioSessionControl2,
                                                              (void **)&control2)) &&
                SUCCEEDED(IAudioSessionControl2_GetProcessId(control2, &pid)) && pid != 0) {
                go_on = visit(pid, context);
            }
            if (control2) IAudioSessionControl2_Release(control2);
            if (control) IAudioSessionControl_Release(control);
        }
    }
    if (sessions) IAudioSessionEnumerator_Release(sessions);
    if (manager) IAudioSessionManager2_Release(manager);
    if (device) IMMDevice_Release(device);
    if (enumerator) IMMDeviceEnumerator_Release(enumerator);
}

typedef struct {
    wchar_t (*names)[64];
    int count;
} AppList;

static bool collect_app(DWORD pid, void *context)
{
    AppList *list = context;
    wchar_t name[64];
    if (pid == GetCurrentProcessId() || !process_name(pid, name, NULL)) { // our own capture is a session too
        return true;
    }
    for (int i = 0; i < list->count; i++) {
        if (_wcsicmp(list->names[i], name) == 0) {
            return true;
        }
    }
    wcscpy(list->names[list->count++], name);
    return list->count < MAX_AUDIO_APPS;
}

int audio_list_apps(wchar_t names[MAX_AUDIO_APPS][64])
{
    AppList list = {names, 0};
    memset(names, 0, MAX_AUDIO_APPS * sizeof(names[0])); // callers compare whole lists
    for_each_session(collect_app, &list);
    return list.count;
}

typedef struct {
    const wchar_t *name;
    DWORD pid;
} AppSearch;

static bool match_app(DWORD pid, void *context)
{
    AppSearch *search = context;
    wchar_t name[64];
    if (process_name(pid, name, NULL) && _wcsicmp(name, search->name) == 0) {
        search->pid = pid;
        return false;
    }
    return true;
}

// Browsers and the like play sound from child processes: capture from the
// topmost process of the same name so the whole application is covered.
static DWORD find_app(const wchar_t *app)
{
    AppSearch search = {app, 0};
    for_each_session(match_app, &search);
    DWORD pid = search.pid;
    for (int depth = 0; pid && depth < 8; depth++) {
        wchar_t name[64];
        DWORD parent = 0;
        if (!process_name(pid, name, &parent) || !parent || !process_name(parent, name, NULL) ||
            _wcsicmp(name, app) != 0) {
            break;
        }
        pid = parent;
    }
    return pid;
}

/* ---- activation of the per-application loopback ---- */

typedef struct {
    IActivateAudioInterfaceCompletionHandler handler;
    IAgileObject agile;
    LONG references;
    HANDLE done;
} ActivationHandler;

static HRESULT STDMETHODCALLTYPE handler_query(IActivateAudioInterfaceCompletionHandler *self, REFIID iid, void **out)
{
    ActivationHandler *handler = (ActivationHandler *)self;
    if (IsEqualIID(iid, &IID_IUnknown) || IsEqualIID(iid, &IID_IActivateAudioInterfaceCompletionHandler)) {
        *out = &handler->handler;
    } else if (IsEqualIID(iid, &IID_AgileObject)) {
        *out = &handler->agile;
    } else {
        *out = NULL;
        return E_NOINTERFACE;
    }
    InterlockedIncrement(&handler->references);
    return S_OK;
}

static ULONG STDMETHODCALLTYPE handler_addref(IActivateAudioInterfaceCompletionHandler *self)
{
    return InterlockedIncrement(&((ActivationHandler *)self)->references);
}

static ULONG STDMETHODCALLTYPE handler_release(IActivateAudioInterfaceCompletionHandler *self)
{
    return InterlockedDecrement(&((ActivationHandler *)self)->references); // lives on the stack
}

static HRESULT STDMETHODCALLTYPE handler_completed(IActivateAudioInterfaceCompletionHandler *self,
                                                   IActivateAudioInterfaceAsyncOperation *operation)
{
    SetEvent(((ActivationHandler *)self)->done);
    return S_OK;
}

static ActivationHandler *agile_owner(IAgileObject *self)
{
    return (ActivationHandler *)((char *)self - offsetof(ActivationHandler, agile));
}

static HRESULT STDMETHODCALLTYPE agile_query(IAgileObject *self, REFIID iid, void **out)
{
    return handler_query(&agile_owner(self)->handler, iid, out);
}

static ULONG STDMETHODCALLTYPE agile_addref(IAgileObject *self)
{
    return handler_addref(&agile_owner(self)->handler);
}

static ULONG STDMETHODCALLTYPE agile_release(IAgileObject *self)
{
    return handler_release(&agile_owner(self)->handler);
}

static IActivateAudioInterfaceCompletionHandlerVtbl s_handler_vtbl = {handler_query, handler_addref, handler_release,
                                                                      handler_completed};
static IAgileObjectVtbl s_agile_vtbl = {agile_query, agile_addref, agile_release};

static HRESULT activate_process_loopback(DWORD pid, IAudioClient **client)
{
    HMODULE module = LoadLibraryW(L"mmdevapi.dll");
    ActivateAsyncFn activate = module ? (ActivateAsyncFn)(void *)GetProcAddress(module, "ActivateAudioInterfaceAsync")
                                      : NULL;
    if (!activate) {
        return E_NOTIMPL;
    }

    ProcessLoopbackParams params = {1, pid, 0};
    PROPVARIANT variant = {0};
    variant.vt = VT_BLOB;
    variant.blob.cbSize = sizeof(params);
    variant.blob.pBlobData = (BYTE *)&params;

    ActivationHandler handler = {{&s_handler_vtbl}, {&s_agile_vtbl}, 1, CreateEventW(NULL, FALSE, FALSE, NULL)};
    IActivateAudioInterfaceAsyncOperation *operation = NULL;
    HRESULT hr = activate(L"VAD\\Process_Loopback", &IID_IAudioClient, &variant, &handler.handler, &operation);
    if (SUCCEEDED(hr)) {
        HRESULT result = E_FAIL;
        IUnknown *unknown = NULL;
        WaitForSingleObject(handler.done, 5000);
        hr = IActivateAudioInterfaceAsyncOperation_GetActivateResult(operation, &result, &unknown);
        if (SUCCEEDED(hr)) {
            hr = result;
        }
        if (SUCCEEDED(hr)) {
            hr = IUnknown_QueryInterface(unknown, &IID_IAudioClient, (void **)client);
        }
        if (unknown) IUnknown_Release(unknown);
        IActivateAudioInterfaceAsyncOperation_Release(operation);
    }
    CloseHandle(handler.done);
    return hr;
}

/* ---- level measurement ---- */

typedef struct {
    int channels;
    bool is_float;
    double lowpass_coefficient;
    double lowpass[2]; // two cascaded one-pole filters
} Meter;

static void meter_init(Meter *meter, const WAVEFORMATEX *format)
{
    meter->channels = format->nChannels;
    meter->is_float = format->wFormatTag == WAVE_FORMAT_IEEE_FLOAT ||
                      (format->wFormatTag == WAVE_FORMAT_EXTENSIBLE &&
                       IsEqualGUID(&((const WAVEFORMATEXTENSIBLE *)format)->SubFormat, &SUBTYPE_IeeeFloat));
    meter->lowpass_coefficient = 1.0 - exp(-2.0 * 3.14159265358979 * BASS_CUTOFF_HZ / format->nSamplesPerSec);
    meter->lowpass[0] = meter->lowpass[1] = 0;
}

static void meter_feed(Meter *meter, const BYTE *data, UINT32 frames, bool silent)
{
    double sum_full = 0, sum_bass = 0;
    const float *samples_float = (const float *)data;
    const int16_t *samples_int = (const int16_t *)data;

    for (UINT32 frame = 0; frame < frames; frame++) {
        double mono = 0;
        if (!silent) {
            for (int channel = 0; channel < meter->channels; channel++) {
                size_t index = (size_t)frame * meter->channels + channel;
                mono += meter->is_float ? samples_float[index] : samples_int[index] / 32768.0;
            }
            mono /= meter->channels;
        }
        meter->lowpass[0] += meter->lowpass_coefficient * (mono - meter->lowpass[0]);
        meter->lowpass[1] += meter->lowpass_coefficient * (meter->lowpass[0] - meter->lowpass[1]);
        sum_full += mono * mono;
        sum_bass += meter->lowpass[1] * meter->lowpass[1];
    }
    if (frames == 0) {
        return;
    }
    float full = (float)sqrt(sum_full / frames);
    float bass = (float)sqrt(sum_bass / frames);
    EnterCriticalSection(&s_lock);
    if (full > s_peak_full) s_peak_full = full;
    if (bass > s_peak_bass) s_peak_bass = bass;
    LeaveCriticalSection(&s_lock);
}

void audio_read(float *full, float *bass)
{
    EnterCriticalSection(&s_lock);
    *full = s_peak_full;
    *bass = s_peak_bass;
    s_peak_full = s_peak_bass = 0;
    LeaveCriticalSection(&s_lock);
}

const wchar_t *audio_status(void)
{
    static wchar_t copy[160];
    EnterCriticalSection(&s_lock);
    wcscpy(copy, s_status);
    LeaveCriticalSection(&s_lock);
    return copy;
}

/* ---- capture thread ---- */

static bool default_device_id(IMMDeviceEnumerator *enumerator, IMMDevice **device, wchar_t id[200])
{
    IMMDevice *found = NULL;
    LPWSTR text = NULL;
    id[0] = 0;
    if (FAILED(IMMDeviceEnumerator_GetDefaultAudioEndpoint(enumerator, eRender, eConsole, &found))) {
        return false;
    }
    if (SUCCEEDED(IMMDevice_GetId(found, &text))) {
        wcsncpy(id, text, 199);
        id[199] = 0;
        CoTaskMemFree(text);
    }
    if (device) {
        *device = found;
    } else {
        IMMDevice_Release(found);
    }
    return true;
}

// One capture session; returns when it breaks, the source vanishes or a stop
// is requested.
static void capture_session(const wchar_t *app)
{
    IMMDeviceEnumerator *enumerator = NULL;
    IMMDevice *device = NULL;
    IAudioClient *client = NULL;
    IAudioCaptureClient *capture = NULL;
    WAVEFORMATEX *mix_format = NULL;
    WAVEFORMATEX pcm_format = {WAVE_FORMAT_PCM, 2, 44100, 44100 * 4, 4, 16, 0};
    const WAVEFORMATEX *format = &pcm_format;
    HANDLE data_event = NULL, process = NULL;
    wchar_t device_id[200] = L"";
    HRESULT hr;

    hr = CoCreateInstance(&CLSID_MMDeviceEnumerator, NULL, CLSCTX_ALL, &IID_IMMDeviceEnumerator,
                          (void **)&enumerator);
    if (FAILED(hr)) {
        set_status(L"Sound capture is not available (0x%08lX)", hr);
        goto done;
    }

    if (app[0]) {
        DWORD pid = find_app(app);
        if (!pid) {
            set_status(L"Waiting for %ls to play sound", app);
            goto done;
        }
        process = OpenProcess(SYNCHRONIZE, FALSE, pid);
        data_event = CreateEventW(NULL, FALSE, FALSE, NULL);
        hr = activate_process_loopback(pid, &client);
        if (SUCCEEDED(hr)) {
            hr = IAudioClient_Initialize(client, AUDCLNT_SHAREMODE_SHARED,
                                         AUDCLNT_STREAMFLAGS_LOOPBACK | AUDCLNT_STREAMFLAGS_EVENTCALLBACK |
                                             AUDCLNT_STREAMFLAGS_AUTOCONVERTPCM,
                                         200000, 0, format, NULL);
        }
        if (SUCCEEDED(hr)) {
            hr = IAudioClient_SetEventHandle(client, data_event);
        }
        if (FAILED(hr)) {
            set_status(hr == E_NOTIMPL ? L"Capturing a single app needs Windows 10 version 2004 or later"
                                       : L"Cannot capture %ls (0x%08lX)",
                       app, hr);
            goto done;
        }
    } else {
        if (!default_device_id(enumerator, &device, device_id)) {
            set_status(L"No sound output device");
            goto done;
        }
        hr = IMMDevice_Activate(device, &IID_IAudioClient, CLSCTX_ALL, NULL, (void **)&client);
        if (SUCCEEDED(hr)) {
            hr = IAudioClient_GetMixFormat(client, &mix_format);
        }
        if (SUCCEEDED(hr)) {
            format = mix_format;
            hr = IAudioClient_Initialize(client, AUDCLNT_SHAREMODE_SHARED, AUDCLNT_STREAMFLAGS_LOOPBACK, 2000000, 0,
                                         format, NULL);
        }
        if (FAILED(hr)) {
            set_status(L"Cannot capture the system sound (0x%08lX)", hr);
            goto done;
        }
    }

    hr = IAudioClient_GetService(client, &IID_IAudioCaptureClient, (void **)&capture);
    if (SUCCEEDED(hr)) {
        hr = IAudioClient_Start(client);
    }
    if (FAILED(hr)) {
        set_status(L"Cannot start the sound capture (0x%08lX)", hr);
        goto done;
    }
    if (app[0]) {
        set_status(L"Listening to %ls", app);
    } else {
        set_status(L"Listening to all system sound");
    }

    Meter meter;
    meter_init(&meter, format);
    HANDLE handles[3] = {s_stop_event};
    DWORD handle_count = 1;
    if (data_event) handles[handle_count++] = data_event;
    if (process) handles[handle_count++] = process;
    DWORD last_check = GetTickCount();

    for (;;) {
        DWORD wait = WaitForMultipleObjects(handle_count, handles, FALSE, 10);
        if (wait == WAIT_OBJECT_0 || (process && wait == WAIT_OBJECT_0 + handle_count - 1)) {
            break; // stop requested or the application quit
        }
        UINT32 packet = 0;
        while (SUCCEEDED(hr = IAudioCaptureClient_GetNextPacketSize(capture, &packet)) && packet > 0) {
            BYTE *data;
            UINT32 frames;
            DWORD flags;
            hr = IAudioCaptureClient_GetBuffer(capture, &data, &frames, &flags, NULL, NULL);
            if (FAILED(hr)) {
                break;
            }
            meter_feed(&meter, data, frames, (flags & AUDCLNT_BUFFERFLAGS_SILENT) != 0);
            IAudioCaptureClient_ReleaseBuffer(capture, frames);
        }
        if (FAILED(hr)) {
            break; // e.g. the output device was unplugged
        }
        if (!app[0] && GetTickCount() - last_check > DEVICE_CHECK_MS) {
            wchar_t current[200];
            last_check = GetTickCount();
            if (default_device_id(enumerator, NULL, current) && wcscmp(current, device_id) != 0) {
                break; // follow the new default output
            }
        }
    }
    IAudioClient_Stop(client);

done:
    if (capture) IAudioCaptureClient_Release(capture);
    if (client) IAudioClient_Release(client);
    if (mix_format) CoTaskMemFree(mix_format);
    if (device) IMMDevice_Release(device);
    if (enumerator) IMMDeviceEnumerator_Release(enumerator);
    if (data_event) CloseHandle(data_event);
    if (process) CloseHandle(process);
}

static DWORD WINAPI capture_thread(void *unused)
{
    CoInitializeEx(NULL, COINIT_MULTITHREADED);
    do {
        capture_session(s_app);
    } while (WaitForSingleObject(s_stop_event, RETRY_MS) == WAIT_TIMEOUT);
    CoUninitialize();
    return 0;
}

void audio_init(void)
{
    InitializeCriticalSection(&s_lock);
}

void audio_start(const wchar_t *app)
{
    audio_stop();
    wcsncpy(s_app, app, 63);
    s_app[63] = 0;
    set_status(L"");
    s_stop_event = CreateEventW(NULL, TRUE, FALSE, NULL);
    s_thread = CreateThread(NULL, 0, capture_thread, NULL, 0, NULL);
}

void audio_stop(void)
{
    if (!s_thread) {
        return;
    }
    SetEvent(s_stop_event);
    WaitForSingleObject(s_thread, INFINITE);
    CloseHandle(s_thread);
    CloseHandle(s_stop_event);
    s_thread = NULL;
    s_peak_full = s_peak_bass = 0;
}
