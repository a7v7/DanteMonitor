// Dante Monitor - listen to two Dante Virtual Soundcard receive channels on
// any Windows playback device (headphones, USB interface, laptop speakers).
//
// Each side is opened either through WASAPI shared mode via miniaudio (DVS in
// WDM mode) or, when built with the ASIO SDK (DM_ASIO), through an ASIO driver
// (DVS in ASIO mode, see asio_device.h). A PI-controlled Hermite resampler (monitor_core.h) absorbs the
// clock difference between the Dante network and the playback device.
//
// Plain Win32, no dependencies beyond miniaudio.h and, optionally, the ASIO SDK.

#ifndef UNICODE
#define UNICODE
#endif
#ifndef _UNICODE
#define _UNICODE
#endif
#define WIN32_LEAN_AND_MEAN
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <commctrl.h>
#include <shlobj.h>

#define MA_ENABLE_ONLY_SPECIFIC_BACKENDS
#define MA_ENABLE_WASAPI
#define MA_NO_DECODING
#define MA_NO_ENCODING
#define MA_NO_GENERATION
#define MA_NO_RESOURCE_MANAGER
#define MA_NO_NODE_GRAPH
#define MA_NO_ENGINE
#define MINIAUDIO_IMPLEMENTATION
#include "../miniaudio.h"

#include "monitor_core.h"
#ifdef DM_ASIO
#include "asio_device.h"
#endif

#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

// ---------------------------------------------------------------------------
// Utilities
// ---------------------------------------------------------------------------
static double NowSec() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

static std::wstring Widen(const char* s) {
    int n = MultiByteToWideChar(CP_UTF8, 0, s, -1, nullptr, 0);
    std::wstring w(n > 0 ? n - 1 : 0, L'\0');
    if (n > 1) MultiByteToWideChar(CP_UTF8, 0, s, -1, &w[0], n);
    return w;
}

static bool ContainsNoCase(const std::wstring& hay, const wchar_t* needle) {
    std::wstring h = hay, n = needle;
    CharLowerBuffW(&h[0], (DWORD)h.size());
    CharLowerBuffW(&n[0], (DWORD)n.size());
    return h.find(n) != std::wstring::npos;
}

static float ToDb(float lin) { return lin > 1e-6f ? 20.0f * std::log10(lin) : -120.0f; }

// ---------------------------------------------------------------------------
// Settings (%APPDATA%\DanteMonitor\settings.ini)
// ---------------------------------------------------------------------------
struct Settings {
    std::wstring inName, outName;
    int chL = 0, chR = 1, mono = 0, latency = 1, volDb = 0, topmost = 0;
    int x = CW_USEDEFAULT, y = CW_USEDEFAULT;
    std::wstring path;

    void Init() {
        wchar_t buf[MAX_PATH];
        if (SUCCEEDED(SHGetFolderPathW(nullptr, CSIDL_APPDATA | CSIDL_FLAG_CREATE, nullptr, 0, buf))) {
            path = std::wstring(buf) + L"\\DanteMonitor";
            CreateDirectoryW(path.c_str(), nullptr);
            path += L"\\settings.ini";
        }
    }
    std::wstring GetStr(const wchar_t* k) {
        wchar_t b[512] = {};
        GetPrivateProfileStringW(L"Monitor", k, L"", b, 512, path.c_str());
        return b;
    }
    int GetInt(const wchar_t* k, int def) { return (int)GetPrivateProfileIntW(L"Monitor", k, def, path.c_str()); }
    void PutStr(const wchar_t* k, const std::wstring& v) { WritePrivateProfileStringW(L"Monitor", k, v.c_str(), path.c_str()); }
    void PutInt(const wchar_t* k, int v) { PutStr(k, std::to_wstring(v)); }

    void Load() {
        if (path.empty()) return;
        inName = GetStr(L"Input");
        outName = GetStr(L"Output");
        chL = GetInt(L"ChL", 0);
        chR = GetInt(L"ChR", 1);
        mono = GetInt(L"Mono", 0);
        latency = GetInt(L"Latency", 1);
        volDb = GetInt(L"VolumeDb", 0);
        topmost = GetInt(L"Topmost", 0);
        std::wstring sx = GetStr(L"X"), sy = GetStr(L"Y");
        if (!sx.empty() && !sy.empty()) { x = _wtoi(sx.c_str()); y = _wtoi(sy.c_str()); }
    }
    void Save() {
        if (path.empty()) return;
        PutStr(L"Input", inName);
        PutStr(L"Output", outName);
        PutInt(L"ChL", chL);
        PutInt(L"ChR", chR);
        PutInt(L"Mono", mono);
        PutInt(L"Latency", latency);
        PutInt(L"VolumeDb", volDb);
        PutInt(L"Topmost", topmost);
        if (x != CW_USEDEFAULT) { PutInt(L"X", x); PutInt(L"Y", y); }
    }
};

// ---------------------------------------------------------------------------
// Audio engine
// ---------------------------------------------------------------------------
static const UINT WM_APP_DEVICE_STOPPED = WM_APP + 1;

struct LatencyPreset { const wchar_t* name; uint32_t periodMs; double marginMs; double capFactor; };
static const LatencyPreset kLatency[] = {
    {L"Low latency",    3,  1.0, 0.0},
    {L"Normal latency", 10, 2.0, 0.5},
    {L"Safe latency",   20, 10.0, 1.0},
};

// One entry of the input or output list.
struct DeviceItem {
    std::wstring name;
    bool isDefault = false;
    bool asio = false;
    ma_device_id id{};       // WASAPI
    CLSID clsid{};           // ASIO
};

struct Engine {
    ma_context ctx{};
    bool ctxOk = false;

    ma_device cap{}, pb{};
    bool capOk = false, pbOk = false;
    bool running = false;
    std::atomic<bool> stopping{false};

    StereoRing ring;
    DriftResampler rs;
    std::vector<float> scratch;          // capture thread only

    std::atomic<int>   chL{0}, chR{1};
    std::atomic<bool>  mono{false};
    std::atomic<float> gain{1.0f};
    PeakAccum peakL, peakR;
    std::atomic<uint64_t> capFrames{0}, pbFrames{0};   // diagnostics

    uint32_t channels = 0, sampleRate = 0;
    uint32_t capPeriod = 0, pbPeriod = 0; // frames at capture rate
    HWND notifyWnd = nullptr;
    WPARAM generation = 0;                // tags ASIO restart requests; stale ones are ignored

#ifdef DM_ASIO
    AsioDevice asioIn{AsioDevice::Input}, asioOut{AsioDevice::Output};
    std::vector<float> outScratch;        // ASIO playback thread only
    uint64_t seenCap = 0, seenPb = 0;     // stall watchdog, UI thread only
    double seenCapT = 0, seenPbT = 0;
#endif

    bool InitContext() {
        ma_backend backends[] = {ma_backend_wasapi};
        ma_context_config cc = ma_context_config_init();
        ctxOk = ma_context_init(backends, 1, &cc, &ctx) == MA_SUCCESS;
        return ctxOk;
    }

    // Shared capture path. fetch(dst, first, m, l, r) writes m interleaved
    // stereo frames, starting at input frame `first`, from channels l and r.
    template <class Fetch> void Capture(uint32_t n, Fetch fetch) {
        const uint32_t ch = channels;
        int l = chL.load(std::memory_order_relaxed);
        int r = chR.load(std::memory_order_relaxed);
        if (l < 0 || (uint32_t)l >= ch) l = 0;
        if (r < 0 || (uint32_t)r >= ch) r = ch > 1 ? 1 : 0;
        if (mono.load(std::memory_order_relaxed)) r = l;
        const double now = NowSec();
        float pl = 0, pr = 0;
        uint32_t done = 0;
        const uint32_t chunk = (uint32_t)(scratch.size() / 2);
        while (done < n) {
            uint32_t m = std::min(chunk, n - done);
            float* dst = scratch.data();
            fetch(dst, done, m, l, r);
            for (uint32_t i = 0; i < m; ++i) {
                pl = std::max(pl, std::fabs(dst[i * 2]));
                pr = std::max(pr, std::fabs(dst[i * 2 + 1]));
            }
            ring.write(dst, m, now);
            done += m;
        }
        capFrames.fetch_add(n, std::memory_order_relaxed);
        peakL.push(pl);
        peakR.push(pr);
    }

    static void OnCapture(ma_device* d, void*, const void* in, ma_uint32 n) {
        Engine* e = (Engine*)d->pUserData;
        const float* src = (const float*)in;
        const uint32_t ch = e->channels;
        e->Capture(n, [=](float* dst, uint32_t first, uint32_t m, int l, int r) {
            const float* f = src + size_t(first) * ch;
            for (uint32_t i = 0; i < m; ++i, f += ch) {
                dst[i * 2] = f[l];
                dst[i * 2 + 1] = f[r];
            }
        });
    }

    static void OnPlayback(ma_device* d, void* out, const void*, ma_uint32 n) {
        Engine* e = (Engine*)d->pUserData;
        e->pbFrames.fetch_add(n, std::memory_order_relaxed);
        e->rs.process(e->ring, (float*)out, n, e->gain.load(std::memory_order_relaxed), NowSec());
    }

    static void OnNotify(const ma_device_notification* p) {
        Engine* e = (Engine*)p->pDevice->pUserData;
        if (p->type == ma_device_notification_type_stopped && !e->stopping.load() && e->notifyWnd)
            PostMessageW(e->notifyWnd, WM_APP_DEVICE_STOPPED, 0, 0);
    }

#ifdef DM_ASIO
    static void OnAsioIn(void* user, void* const* bufs, uint32_t n) {
        Engine* e = (Engine*)user;
        e->Capture(n, [=](float* dst, uint32_t first, uint32_t m, int l, int r) {
            const int c[2] = {l, r};
            for (int k = 0; k < 2; ++k) {
                const PcmFormat f = e->asioIn.format(c[k]);
                PcmToFloat(f, (const char*)bufs[c[k]] + first * PcmBytes(f), dst + k, 2, m);
            }
        });
    }

    static void OnAsioOut(void* user, void* const* bufs, uint32_t n) {
        Engine* e = (Engine*)user;
        float* tmp = e->outScratch.data();
        e->pbFrames.fetch_add(n, std::memory_order_relaxed);
        e->rs.process(e->ring, tmp, n, e->gain.load(std::memory_order_relaxed), NowSec());
        for (uint32_t c = 0; c < e->asioOut.channels(); ++c)
            FloatToPcm(e->asioOut.format(c), tmp + c, 2, bufs[c], n);
    }

    std::function<void()> AsioLost() {
        HWND w = notifyWnd;
        WPARAM gen = generation;
        return [w, gen] { PostMessageW(w, WM_APP_DEVICE_STOPPED, gen, 0); };
    }

    // ASIO has no "device gone" notification: an unplugged interface usually
    // just stops calling back. True if either ASIO side has been silent for 2 s.
    bool Stalled(double now) {
        if (!running) return false;
        const uint64_t c = capFrames.load(), p = pbFrames.load();
        if (c != seenCap) { seenCap = c; seenCapT = now; }
        if (p != seenPb)  { seenPb = p;  seenPbT = now; }
        return (asioIn.isOpen() && now - seenCapT > 2.0) || (asioOut.isOpen() && now - seenPbT > 2.0);
    }
#else
    bool Stalled(double) { return false; }
#endif

    void Stop() {
        stopping = true;
#ifdef DM_ASIO
        asioIn.Close();
        asioOut.Close();
#endif
        if (capOk) { ma_device_uninit(&cap); capOk = false; }
        if (pbOk)  { ma_device_uninit(&pb);  pbOk = false; }
        running = false;
        stopping = false;
    }

    std::wstring OpenInput(const DeviceItem& in, const LatencyPreset& lp) {
#ifdef DM_ASIO
        if (in.asio) {
            std::wstring err = asioIn.Open(in.clsid, 0, OnAsioIn, this, AsioLost());
            if (!err.empty()) return L"ASIO input: " + err;
            channels = asioIn.channels();
            sampleRate = asioIn.sampleRate();
            capPeriod = asioIn.bufferFrames();
            return L"";
        }
#endif
        ma_device_config c = ma_device_config_init(ma_device_type_capture);
        c.capture.pDeviceID = &in.id;
        c.capture.format = ma_format_f32;
        c.capture.channels = 0;              // native channel count
        c.capture.shareMode = ma_share_mode_shared;
        c.sampleRate = 0;                    // native rate
        c.periodSizeInMilliseconds = lp.periodMs;
        c.performanceProfile = ma_performance_profile_low_latency;
        c.dataCallback = OnCapture;
        c.notificationCallback = OnNotify;
        c.pUserData = this;
        c.wasapi.noAutoStreamRouting = MA_TRUE;
        if (ma_device_init(&ctx, &c, &cap) != MA_SUCCESS)
            return L"Could not open input device";
        capOk = true;
        channels = cap.capture.channels;
        sampleRate = cap.sampleRate;
        capPeriod = cap.capture.internalPeriodSizeInFrames;
        return L"";
    }

    // Call after OpenInput: the output follows the input's sample rate.
    std::wstring OpenOutput(const DeviceItem& out, const LatencyPreset& lp) {
#ifdef DM_ASIO
        if (out.asio) {
            std::wstring err = asioOut.Open(out.clsid, sampleRate, OnAsioOut, this, AsioLost());
            if (!err.empty()) return L"ASIO output: " + err;
            pbPeriod = asioOut.bufferFrames();
            outScratch.assign(size_t(pbPeriod) * 2, 0.0f);
            return L"";
        }
#endif
        ma_device_config p = ma_device_config_init(ma_device_type_playback);
        p.playback.pDeviceID = &out.id;
        p.playback.format = ma_format_f32;
        p.playback.channels = 2;
        p.playback.shareMode = ma_share_mode_shared;
        p.sampleRate = sampleRate;           // miniaudio converts if the output runs another rate
        p.periodSizeInMilliseconds = lp.periodMs;
        p.performanceProfile = ma_performance_profile_low_latency;
        p.dataCallback = OnPlayback;
        p.notificationCallback = OnNotify;
        p.pUserData = this;
        p.wasapi.noAutoStreamRouting = MA_TRUE;
        if (ma_device_init(&ctx, &p, &pb) != MA_SUCCESS)
            return L"Could not open output device";
        pbOk = true;
        pbPeriod = (uint32_t)((uint64_t)pb.playback.internalPeriodSizeInFrames * sampleRate /
                              std::max<ma_uint32>(1, pb.playback.internalSampleRate));
        return L"";
    }

    // Returns empty string on success, else an error message.
    std::wstring Start(const DeviceItem& in, const DeviceItem& out, int latency) {
        Stop();
        ++generation;
        const LatencyPreset& lp = kLatency[latency];

        std::wstring err = OpenInput(in, lp);
        if (err.empty()) err = OpenOutput(out, lp);
        if (!err.empty()) { Stop(); return err; }

        uint32_t target = pbPeriod + (uint32_t)(lp.capFactor * capPeriod) +
                          (uint32_t)(lp.marginMs * 1e-3 * sampleRate) + 4;
        ring.init(std::max<uint32_t>(sampleRate, target * 8));   // >= 1 s
        rs.reset(target, sampleRate);
        scratch.assign(4096 * 2, 0.0f);

        bool ok = true;
        if (capOk) ok = ma_device_start(&cap) == MA_SUCCESS;
        if (ok && pbOk) ok = ma_device_start(&pb) == MA_SUCCESS;
#ifdef DM_ASIO
        if (ok && in.asio) ok = asioIn.Start();
        if (ok && out.asio) ok = asioOut.Start();
        seenCapT = seenPbT = NowSec();
#endif
        if (!ok) {
            Stop();
            return L"Could not start audio";
        }
        running = true;
        return L"";
    }
};

// ---------------------------------------------------------------------------
// UI
// ---------------------------------------------------------------------------
enum {
    IDC_IN = 101, IDC_OUT, IDC_CHL, IDC_CHR, IDC_MONO, IDC_LAT, IDC_VOL, IDC_VOLTXT,
    IDM_TOPMOST = 0x0110, IDT_METER = 1, IDT_RETRY = 2,
};

struct Meter {
    float disp = -120, hold = -120;
    double holdT = 0, clipT = -100;
};

struct App {
    HINSTANCE inst{};
    HWND wnd{}, cbIn{}, cbOut{}, cbL{}, cbR{}, chkMono{}, cbLat{}, trkVol{}, lblVol{};
    HFONT font{};
    int dpi = 96;
    Settings st;
    Engine eng;
    std::vector<DeviceItem> ins, outs;
    Meter m[2];
    RECT meterRc[2]{}, scaleRc{}, statusRc{};
    std::wstring status;
    bool wantRun = false;
    double lastT = 0;

    int S(int v) const { return MulDiv(v, dpi, 96); }
} g;

static void SetStatus(const std::wstring& s) {
    if (s != g.status) { g.status = s; InvalidateRect(g.wnd, &g.statusRc, FALSE); }
}

static void EnumerateDevices() {
    g.ins.clear(); g.outs.clear();
    ma_device_info *pi = nullptr, *ci = nullptr;
    ma_uint32 pn = 0, cn = 0;
    if (ma_context_get_devices(&g.eng.ctx, &pi, &pn, &ci, &cn) == MA_SUCCESS) {
        auto add = [](std::vector<DeviceItem>& v, const ma_device_info& i) {
            DeviceItem d;
            d.name = Widen(i.name);
            d.isDefault = i.isDefault != 0;
            d.id = i.id;
            v.push_back(d);
        };
        for (ma_uint32 i = 0; i < pn; ++i) add(g.outs, pi[i]);
        for (ma_uint32 i = 0; i < cn; ++i) add(g.ins, ci[i]);
    }
#ifdef DM_ASIO
    // After the WASAPI devices, so DVS in WDM mode stays the first choice.
    for (const AsioDriverEntry& e : ListAsioDrivers()) {
        DeviceItem d;
        d.name = L"ASIO: " + e.name;
        d.asio = true;
        d.clsid = e.clsid;
        g.ins.push_back(d);
        g.outs.push_back(d);
    }
#endif
}

// Fill a combo with device names; select `want` by name, else fallback.
static void FillDeviceCombo(HWND cb, const std::vector<DeviceItem>& v, const std::wstring& want,
                            const wchar_t* prefer) {
    SendMessageW(cb, CB_RESETCONTENT, 0, 0);
    int sel = -1, pref = -1, def = -1;
    for (size_t i = 0; i < v.size(); ++i) {
        const std::wstring& n = v[i].name;
        SendMessageW(cb, CB_ADDSTRING, 0, (LPARAM)n.c_str());
        if (!want.empty() && n == want) sel = (int)i;
        if (prefer && pref < 0 && ContainsNoCase(n, prefer)) pref = (int)i;
        if (v[i].isDefault && def < 0) def = (int)i;
    }
    if (sel < 0) sel = pref >= 0 ? pref : (def >= 0 ? def : (v.empty() ? -1 : 0));
    SendMessageW(cb, CB_SETCURSEL, sel, 0);
}

static std::wstring ComboText(HWND cb) {
    int i = (int)SendMessageW(cb, CB_GETCURSEL, 0, 0);
    if (i < 0) return L"";
    int n = (int)SendMessageW(cb, CB_GETLBTEXTLEN, i, 0);
    std::wstring s(n, L'\0');
    SendMessageW(cb, CB_GETLBTEXT, i, (LPARAM)&s[0]);
    return s;
}

static void FillChannelCombos() {
    uint32_t n = g.eng.running ? g.eng.channels : 0;
    for (int k = 0; k < 2; ++k) {
        HWND cb = k ? g.cbR : g.cbL;
        SendMessageW(cb, CB_RESETCONTENT, 0, 0);
        for (uint32_t i = 0; i < n; ++i) {
            wchar_t b[16];
            swprintf(b, 16, L"%s %u", k ? L"R" : L"L", i + 1);
            SendMessageW(cb, CB_ADDSTRING, 0, (LPARAM)b);
        }
        int want = k ? g.st.chR : g.st.chL;
        if (n && want >= (int)n) want = std::min<int>(k, (int)n - 1);
        SendMessageW(cb, CB_SETCURSEL, n ? want : -1, 0);
        (k ? g.eng.chR : g.eng.chL).store(want);
    }
    EnableWindow(g.cbL, n > 0);
    EnableWindow(g.cbR, n > 0 && !g.st.mono);
}

static void StartAudio() {
    g.wantRun = true;
    KillTimer(g.wnd, IDT_RETRY);
    int ii = (int)SendMessageW(g.cbIn, CB_GETCURSEL, 0, 0);
    int oi = (int)SendMessageW(g.cbOut, CB_GETCURSEL, 0, 0);
    if (ii < 0 || ii >= (int)g.ins.size() || oi < 0 || oi >= (int)g.outs.size()) {
        g.eng.Stop();
        FillChannelCombos();
        SetStatus(g.ins.empty() ? L"No input devices. Is Dante Virtual Soundcard running?"
                                : L"Select an input and an output");
        return;
    }
    const DeviceItem &in = g.ins[ii], &out = g.outs[oi];
    if (in.asio && out.asio && in.clsid == out.clsid) {
        g.eng.Stop();
        FillChannelCombos();
        SetStatus(L"Input and output can't use the same ASIO driver");
        return;
    }
    g.st.inName = ComboText(g.cbIn);
    g.st.outName = ComboText(g.cbOut);
    g.eng.mono = g.st.mono != 0;
    std::wstring err = g.eng.Start(in, out, g.st.latency);
    FillChannelCombos();
    if (!err.empty()) {
        SetStatus(err + L" - retrying...");
        SetTimer(g.wnd, IDT_RETRY, in.asio || out.asio ? 5000 : 2000, nullptr);   // loading a driver is slow
    } else {
        SetStatus(L"Starting...");
    }
    g.st.Save();
}

static void RefreshDevices(bool restartIfChanged) {
    std::wstring in = ComboText(g.cbIn), out = ComboText(g.cbOut);
    EnumerateDevices();
    FillDeviceCombo(g.cbIn, g.ins, in.empty() ? g.st.inName : in, L"dante");
    FillDeviceCombo(g.cbOut, g.outs, out.empty() ? g.st.outName : out, nullptr);
    if (restartIfChanged && (ComboText(g.cbIn) != in || ComboText(g.cbOut) != out)) StartAudio();
}

static void UpdateVolumeLabel() {
    wchar_t b[32];
    if (g.st.volDb <= -40) swprintf(b, 32, L"Mute");
    else swprintf(b, 32, L"%+d dB", g.st.volDb);
    SetWindowTextW(g.lblVol, b);
    g.eng.gain = g.st.volDb <= -40 ? 0.0f : std::pow(10.0f, g.st.volDb / 20.0f);
}

// ---- Meter drawing ----------------------------------------------------------
static const float kDbMin = -60.0f;
static float DbToX(float db, const RECT& r) {
    float t = (std::max(kDbMin, std::min(0.0f, db)) - kDbMin) / -kDbMin;
    return r.left + t * (r.right - r.left);
}

static void FillRectColor(HDC dc, const RECT& r, COLORREF c) {
    HBRUSH b = CreateSolidBrush(c);
    FillRect(dc, &r, b);
    DeleteObject(b);
}

static void DrawMeter(HDC dc, int k, double now) {
    const RECT& r = g.meterRc[k];
    FillRectColor(dc, r, RGB(24, 26, 30));
    const Meter& m = g.m[k];
    struct Zone { float lo, hi; COLORREF on, off; };
    const Zone zones[] = {
        {-60, -18, RGB(46, 204, 113), RGB(24, 60, 38)},
        {-18, -6,  RGB(241, 196, 15), RGB(66, 58, 20)},
        {-6,  0,   RGB(231, 76, 60),  RGB(70, 30, 28)},
    };
    RECT in = {r.left + 1, r.top + 1, r.right - 1, r.bottom - 1};
    for (const Zone& z : zones) {
        RECT zr = in;
        zr.left = (LONG)DbToX(z.lo, in);
        zr.right = (LONG)DbToX(z.hi, in);
        FillRectColor(dc, zr, z.off);
        if (m.disp > z.lo) {
            RECT lit = zr;
            lit.right = (LONG)DbToX(std::min(m.disp, z.hi), in);
            FillRectColor(dc, lit, z.on);
        }
    }
    if (m.hold > kDbMin) {
        int x = (int)DbToX(m.hold, in);
        RECT h = {x - g.S(1), in.top, x + g.S(1), in.bottom};
        FillRectColor(dc, h, RGB(235, 235, 235));
    }
    // clip lamp at the right end
    RECT lamp = {r.right + g.S(4), r.top, r.right + g.S(16), r.bottom};
    FillRectColor(dc, lamp, (now - m.clipT) < 2.0 ? RGB(255, 40, 40) : RGB(70, 30, 28));
    // channel tag
    SetBkMode(dc, TRANSPARENT);
    SetTextColor(dc, RGB(220, 220, 220));
    RECT tr = {in.left + g.S(4), in.top, in.right, in.bottom};
    wchar_t tag[48];
    if (m.hold > -119) swprintf(tag, 48, L"%s   %.1f dBFS", k ? L"R" : L"L", m.hold);
    else swprintf(tag, 48, L"%s", k ? L"R" : L"L");
    DrawTextW(dc, tag, -1, &tr, DT_LEFT | DT_VCENTER | DT_SINGLELINE);
}

static void DrawScale(HDC dc) {
    RECT r = g.scaleRc;
    FillRect(dc, &r, GetSysColorBrush(COLOR_BTNFACE));
    SetBkMode(dc, TRANSPARENT);
    SetTextColor(dc, GetSysColor(COLOR_GRAYTEXT));
    const int marks[] = {-60, -48, -36, -24, -18, -12, -6, -3, 0};
    RECT m = g.meterRc[1];
    m.left += 1; m.right -= 1;
    for (int db : marks) {
        int x = (int)DbToX((float)db, m);
        wchar_t b[8];
        swprintf(b, 8, L"%d", db);
        RECT t = {x - g.S(14), r.top, x + g.S(14), r.bottom};
        if (t.left < 0) OffsetRect(&t, -t.left, 0);
        DrawTextW(dc, b, -1, &t, DT_CENTER | DT_TOP | DT_SINGLELINE);
    }
}

static void DrawStatus(HDC dc) {
    RECT r = g.statusRc;
    FillRect(dc, &r, GetSysColorBrush(COLOR_BTNFACE));
    SetBkMode(dc, TRANSPARENT);
    SetTextColor(dc, GetSysColor(COLOR_GRAYTEXT));
    DrawTextW(dc, g.status.c_str(), -1, &r, DT_LEFT | DT_VCENTER | DT_SINGLELINE | DT_END_ELLIPSIS);
}

static void PaintAll(HWND hwnd) {
    PAINTSTRUCT ps;
    HDC dc = BeginPaint(hwnd, &ps);
    RECT cr; GetClientRect(hwnd, &cr);
    HDC mem = CreateCompatibleDC(dc);
    HBITMAP bmp = CreateCompatibleBitmap(dc, cr.right, cr.bottom);
    HGDIOBJ ob = SelectObject(mem, bmp);
    HGDIOBJ of = SelectObject(mem, g.font);
    FillRect(mem, &cr, GetSysColorBrush(COLOR_BTNFACE));
    double now = NowSec();
    DrawMeter(mem, 0, now);
    DrawMeter(mem, 1, now);
    DrawScale(mem);
    DrawStatus(mem);
    BitBlt(dc, ps.rcPaint.left, ps.rcPaint.top, ps.rcPaint.right - ps.rcPaint.left,
           ps.rcPaint.bottom - ps.rcPaint.top, mem, ps.rcPaint.left, ps.rcPaint.top, SRCCOPY);
    SelectObject(mem, of);
    SelectObject(mem, ob);
    DeleteObject(bmp);
    DeleteDC(mem);
    EndPaint(hwnd, &ps);
}

static void OnMeterTimer() {
    double now = NowSec();
    if (g.eng.Stalled(now)) PostMessageW(g.wnd, WM_APP_DEVICE_STOPPED, g.eng.generation, 0);
    double dt = g.lastT > 0 ? now - g.lastT : 0.033;
    g.lastT = now;
    float p[2] = {g.eng.peakL.take(), g.eng.peakR.take()};
#ifdef DM_DEBUG
    {
        static FILE* f = _wfopen(L"dm_debug.log", L"w");
        if (f) {
            fprintf(f, "t=%.2f cap=%llu pb=%llu avail=%u fill=%.1f tgt=%u ppm=%.1f ur=%u or=%u pk=%.3f/%.3f capP=%u pbP=%u\n",
                    now, (unsigned long long)g.eng.capFrames.load(), (unsigned long long)g.eng.pbFrames.load(),
                    g.eng.ring.available(), g.eng.rs.stats.fillFrames.load(), g.eng.rs.target(),
                    g.eng.rs.stats.ppm.load(), g.eng.rs.stats.underruns.load(), g.eng.rs.stats.overruns.load(),
                    p[0], p[1], g.eng.capPeriod, g.eng.pbPeriod);
            fflush(f);
        }
    }
#endif
    if (!g.eng.running) p[0] = p[1] = 0;
    for (int k = 0; k < 2; ++k) {
        Meter& m = g.m[k];
        float db = ToDb(p[k]);
        m.disp = std::max(db, m.disp - float(24.0 * dt));   // 24 dB/s fall
        if (m.disp < -120) m.disp = -120;
        if (db >= m.hold) { m.hold = db; m.holdT = now; }                 // peak hold 1.5 s,
        else if (now - m.holdT > 1.5) m.hold = std::max(db, m.hold - float(12.0 * dt)); // then fall
        if (p[k] >= 0.999f) m.clipT = now;
    }
    RECT u = g.meterRc[0];
    UnionRect(&u, &u, &g.meterRc[1]);
    u.right += g.S(20);
    InvalidateRect(g.wnd, &u, FALSE);

    // status line
    if (g.eng.running) {
        const DriftStats& s = g.eng.rs.stats;
        double sr = g.eng.sampleRate;
        wchar_t b[256];
        if (s.locked.load()) {
            swprintf(b, 256, L"%u ch @ %.1f kHz   buffer %.1f ms   drift %+.0f ppm   dropouts %u",
                     g.eng.channels, sr / 1000.0,
                     (g.eng.capPeriod + s.fillFrames.load() + g.eng.pbPeriod) * 1000.0 / sr,
                     s.ppm.load(), s.underruns.load() + s.overruns.load());
        } else {
            swprintf(b, 256, L"%u ch @ %.1f kHz   waiting for audio...", g.eng.channels, sr / 1000.0);
        }
        SetStatus(b);
    }
}

// ---- Layout ----------------------------------------------------------------
static HWND MakeCombo(int id, int x, int y, int w) {
    HWND h = CreateWindowExW(0, WC_COMBOBOXW, L"", WS_CHILD | WS_VISIBLE | WS_TABSTOP | CBS_DROPDOWNLIST | WS_VSCROLL,
                             g.S(x), g.S(y), g.S(w), g.S(300), g.wnd, (HMENU)(INT_PTR)id, g.inst, nullptr);
    SendMessageW(h, WM_SETFONT, (WPARAM)g.font, TRUE);
    return h;
}

static void CreateControls() {
    const int W = 440;           // logical client width
    const int col = (W - 30) / 2;
    g.cbIn  = MakeCombo(IDC_IN, 10, 10, col);
    g.cbOut = MakeCombo(IDC_OUT, 20 + col, 10, col);

    g.cbL = MakeCombo(IDC_CHL, 10, 42, 70);
    g.cbR = MakeCombo(IDC_CHR, 86, 42, 70);
    g.chkMono = CreateWindowExW(0, WC_BUTTONW, L"Mono (L to both)", WS_CHILD | WS_VISIBLE | WS_TABSTOP | BS_AUTOCHECKBOX,
                                g.S(166), g.S(44), g.S(120), g.S(20), g.wnd, (HMENU)IDC_MONO, g.inst, nullptr);
    SendMessageW(g.chkMono, WM_SETFONT, (WPARAM)g.font, TRUE);
    g.cbLat = MakeCombo(IDC_LAT, 20 + col + 70, 42, col - 70);
    for (const auto& l : kLatency) SendMessageW(g.cbLat, CB_ADDSTRING, 0, (LPARAM)l.name);

    const int mx = 10, mw = W - 20 - 20;
    g.meterRc[0] = {g.S(mx), g.S(78), g.S(mx + mw), g.S(98)};
    g.meterRc[1] = {g.S(mx), g.S(102), g.S(mx + mw), g.S(122)};
    g.scaleRc = {g.S(0), g.S(124), g.S(W), g.S(140)};

    HWND lbl = CreateWindowExW(0, WC_STATICW, L"Volume", WS_CHILD | WS_VISIBLE, g.S(10), g.S(150), g.S(50), g.S(20),
                               g.wnd, nullptr, g.inst, nullptr);
    SendMessageW(lbl, WM_SETFONT, (WPARAM)g.font, TRUE);
    g.trkVol = CreateWindowExW(0, TRACKBAR_CLASSW, L"", WS_CHILD | WS_VISIBLE | WS_TABSTOP | TBS_NOTICKS,
                               g.S(60), g.S(146), g.S(W - 130), g.S(26), g.wnd, (HMENU)IDC_VOL, g.inst, nullptr);
    SendMessageW(g.trkVol, TBM_SETRANGE, TRUE, MAKELPARAM(0, 52));   // -40..+12 dB
    g.lblVol = CreateWindowExW(0, WC_STATICW, L"", WS_CHILD | WS_VISIBLE | SS_RIGHT, g.S(W - 66), g.S(150), g.S(56),
                               g.S(20), g.wnd, (HMENU)IDC_VOLTXT, g.inst, nullptr);
    SendMessageW(g.lblVol, WM_SETFONT, (WPARAM)g.font, TRUE);

    g.statusRc = {g.S(10), g.S(178), g.S(W - 10), g.S(198)};
}

// ---- Window proc -----------------------------------------------------------
static LRESULT CALLBACK WndProc(HWND hwnd, UINT msg, WPARAM wp, LPARAM lp) {
    switch (msg) {
    case WM_CREATE: {
        g.wnd = hwnd;
        CreateControls();
        HMENU sys = GetSystemMenu(hwnd, FALSE);
        AppendMenuW(sys, MF_SEPARATOR, 0, nullptr);
        AppendMenuW(sys, MF_STRING | (g.st.topmost ? MF_CHECKED : 0), IDM_TOPMOST, L"Always on top");

        SendMessageW(g.chkMono, BM_SETCHECK, g.st.mono ? BST_CHECKED : BST_UNCHECKED, 0);
        if (g.st.latency < 0 || g.st.latency > 2) g.st.latency = 1;
        SendMessageW(g.cbLat, CB_SETCURSEL, g.st.latency, 0);
        g.st.volDb = std::max(-40, std::min(12, g.st.volDb));
        SendMessageW(g.trkVol, TBM_SETPOS, TRUE, g.st.volDb + 40);
        UpdateVolumeLabel();

        g.eng.notifyWnd = hwnd;
        if (!g.eng.InitContext()) {
            SetStatus(L"Could not initialise WASAPI");
        } else {
            RefreshDevices(false);
            StartAudio();
        }
        SetTimer(hwnd, IDT_METER, 33, nullptr);
        return 0;
    }
    case WM_COMMAND: {
        int id = LOWORD(wp), code = HIWORD(wp);
        if ((id == IDC_IN || id == IDC_OUT) && code == CBN_DROPDOWN) {
            RefreshDevices(false);            // pick up devices that appeared (e.g. DVS started)
        } else if ((id == IDC_IN || id == IDC_OUT) && code == CBN_SELCHANGE) {
            StartAudio();
        } else if (id == IDC_LAT && code == CBN_SELCHANGE) {
            g.st.latency = (int)SendMessageW(g.cbLat, CB_GETCURSEL, 0, 0);
            StartAudio();
        } else if ((id == IDC_CHL || id == IDC_CHR) && code == CBN_SELCHANGE) {
            int v = (int)SendMessageW((HWND)lp, CB_GETCURSEL, 0, 0);
            if (id == IDC_CHL) { g.st.chL = v; g.eng.chL = v; } else { g.st.chR = v; g.eng.chR = v; }
            g.m[0] = g.m[1] = Meter{};
            g.st.Save();
        } else if (id == IDC_MONO && code == BN_CLICKED) {
            g.st.mono = SendMessageW(g.chkMono, BM_GETCHECK, 0, 0) == BST_CHECKED;
            g.eng.mono = g.st.mono != 0;
            EnableWindow(g.cbR, g.eng.running && !g.st.mono);
            g.st.Save();
        }
        return 0;
    }
    case WM_HSCROLL:
        if ((HWND)lp == g.trkVol) {
            g.st.volDb = (int)SendMessageW(g.trkVol, TBM_GETPOS, 0, 0) - 40;
            UpdateVolumeLabel();
            if (LOWORD(wp) == TB_ENDTRACK) g.st.Save();
        }
        return 0;
    case WM_LBUTTONDOWN: {                    // click a meter to reset peak hold / clip
        POINT pt = {(short)LOWORD(lp), (short)HIWORD(lp)};
        for (int k = 0; k < 2; ++k) {
            RECT r = g.meterRc[k]; r.right += g.S(20);
            if (PtInRect(&r, pt)) { g.m[0].hold = g.m[1].hold = -120; g.m[0].clipT = g.m[1].clipT = -100; }
        }
        return 0;
    }
    case WM_TIMER:
        if (wp == IDT_METER) OnMeterTimer();
        else if (wp == IDT_RETRY) {
            KillTimer(hwnd, IDT_RETRY);
            RefreshDevices(false);
            // Don't silently fall back to another device (e.g. the laptop mic)
            // while the chosen one is missing - wait for it to come back.
            if ((!g.st.inName.empty() && ComboText(g.cbIn) != g.st.inName) ||
                (!g.st.outName.empty() && ComboText(g.cbOut) != g.st.outName)) {
                SetStatus(L"Waiting for " + (ComboText(g.cbIn) != g.st.inName ? g.st.inName : g.st.outName) + L"...");
                SetTimer(hwnd, IDT_RETRY, 2000, nullptr);
            } else {
                StartAudio();
            }
        }
        return 0;
    case WM_APP_DEVICE_STOPPED:
        // wp: engine generation for ASIO, 0 for WASAPI
        if (g.wantRun && (wp == 0 || (wp == g.eng.generation && g.eng.running))) {
            g.eng.Stop();
            SetStatus(L"Audio device stopped - retrying...");
            SetTimer(hwnd, IDT_RETRY, 2000, nullptr);
        }
        return 0;
    case WM_SYSCOMMAND:
        if ((wp & 0xFFF0) == IDM_TOPMOST) {
            g.st.topmost = !g.st.topmost;
            SetWindowPos(hwnd, g.st.topmost ? HWND_TOPMOST : HWND_NOTOPMOST, 0, 0, 0, 0, SWP_NOMOVE | SWP_NOSIZE);
            CheckMenuItem(GetSystemMenu(hwnd, FALSE), IDM_TOPMOST, g.st.topmost ? MF_CHECKED : MF_UNCHECKED);
            g.st.Save();
            return 0;
        }
        break;
    case WM_ERASEBKGND:
        return 1;
    case WM_PAINT:
        PaintAll(hwnd);
        return 0;
    case WM_CTLCOLORSTATIC:
    case WM_CTLCOLORBTN:
        SetBkColor((HDC)wp, GetSysColor(COLOR_BTNFACE));
        return (LRESULT)GetSysColorBrush(COLOR_BTNFACE);
    case WM_DESTROY: {
        g.wantRun = false;
        KillTimer(hwnd, IDT_METER);
        g.eng.Stop();
        RECT wr;
        if (!IsIconic(hwnd) && GetWindowRect(hwnd, &wr)) { g.st.x = wr.left; g.st.y = wr.top; }
        g.st.Save();
        PostQuitMessage(0);
        return 0;
    }
    }
    return DefWindowProcW(hwnd, msg, wp, lp);
}

int WINAPI wWinMain(HINSTANCE inst, HINSTANCE, LPWSTR, int show) {
    g.inst = inst;
    CoInitializeEx(nullptr, COINIT_MULTITHREADED);
    INITCOMMONCONTROLSEX icc = {sizeof(icc), ICC_STANDARD_CLASSES | ICC_BAR_CLASSES};
    InitCommonControlsEx(&icc);

    HDC sdc = GetDC(nullptr);
    g.dpi = GetDeviceCaps(sdc, LOGPIXELSY);
    ReleaseDC(nullptr, sdc);

    NONCLIENTMETRICSW ncm = {sizeof(ncm)};
    SystemParametersInfoW(SPI_GETNONCLIENTMETRICS, sizeof(ncm), &ncm, 0);
    g.font = CreateFontIndirectW(&ncm.lfMessageFont);

    g.st.Init();
    g.st.Load();

    WNDCLASSEXW wc = {sizeof(wc)};
    wc.lpfnWndProc = WndProc;
    wc.hInstance = inst;
    wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
    wc.hIcon = LoadIconW(inst, MAKEINTRESOURCEW(1));
    wc.hIconSm = wc.hIcon;
    wc.hbrBackground = GetSysColorBrush(COLOR_BTNFACE);
    wc.lpszClassName = L"DanteMonitorWnd";
    RegisterClassExW(&wc);

    DWORD style = WS_OVERLAPPED | WS_CAPTION | WS_SYSMENU | WS_MINIMIZEBOX;
    DWORD exStyle = g.st.topmost ? WS_EX_TOPMOST : 0;
    RECT r = {0, 0, g.S(440), g.S(206)};
    AdjustWindowRectEx(&r, style, FALSE, exStyle);
    int x = g.st.x, y = g.st.y;
    // keep the window on a visible monitor
    if (x != CW_USEDEFAULT) {
        POINT pt = {x + 40, y + 10};
        if (!MonitorFromPoint(pt, MONITOR_DEFAULTTONULL)) x = y = CW_USEDEFAULT;
    }
    HWND hwnd = CreateWindowExW(exStyle, wc.lpszClassName, L"Dante Monitor", style, x, y,
                                r.right - r.left, r.bottom - r.top, nullptr, nullptr, inst, nullptr);
    if (!hwnd) return 1;
    ShowWindow(hwnd, show);
    UpdateWindow(hwnd);

    MSG msg;
    while (GetMessageW(&msg, nullptr, 0, 0) > 0) {
        if (!IsDialogMessageW(hwnd, &msg)) {
            TranslateMessage(&msg);
            DispatchMessageW(&msg);
        }
    }
    if (g.eng.ctxOk) ma_context_uninit(&g.eng.ctx);
    DeleteObject(g.font);
    CoUninitialize();
    return 0;
}
