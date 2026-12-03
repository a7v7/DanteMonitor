// asio_device.h - minimal ASIO host for one direction of one driver.
//
// Talks to IASIO directly rather than through the SDK's asio.cpp/asiodrivers.cpp
// because those keep a single global driver, and the monitor needs two at once
// (e.g. DVS in, USB interface out).
//
// Threading: ASIO drivers are apartment-threaded COM objects without proxies,
// so each device lives on its own STA thread with a message pump. All driver
// calls run there; buffer callbacks arrive on the driver's own thread.
//
// Needs the Steinberg ASIO SDK headers (ASIOSDK_DIR in CMake).
#pragma once
#include <windows.h>
#include <objbase.h>
#include <process.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>
#include <functional>
#include <string>
#include <vector>

#include "sample_convert.h"

#pragma pack(push, 4)        // the SDK header only does this for MSVC
#include "asiosys.h"
#include "asio.h"
#pragma pack(pop)
#include "iasiodrv.h"

struct AsioDriverEntry {
    std::wstring name;
    CLSID clsid;
};

// Drivers registered for this process' bitness. Registered does not mean the
// hardware is connected; only opening the driver tells.
inline std::vector<AsioDriverEntry> ListAsioDrivers() {
    std::vector<AsioDriverEntry> v;
    HKEY root;
    if (RegOpenKeyExW(HKEY_LOCAL_MACHINE, L"SOFTWARE\\ASIO", 0, KEY_READ, &root) != ERROR_SUCCESS) return v;
    wchar_t key[256];
    for (DWORD i = 0;; ++i) {
        DWORD len = 256;
        if (RegEnumKeyExW(root, i, key, &len, nullptr, nullptr, nullptr, nullptr) != ERROR_SUCCESS) break;
        wchar_t id[64] = {};
        DWORD cb = sizeof(id);
        AsioDriverEntry e;
        if (RegGetValueW(root, key, L"CLSID", RRF_RT_REG_SZ, nullptr, id, &cb) == ERROR_SUCCESS &&
            SUCCEEDED(CLSIDFromString(id, &e.clsid))) {
            e.name = key;
            v.push_back(e);
        }
    }
    RegCloseKey(root);
    return v;
}

class AsioDevice {
public:
    enum Dir { Input = 0, Output = 1 };

    // Called on the driver's thread. `bufs[c]` is channel c, in format(c).
    typedef void (*Process)(void* user, void* const* bufs, uint32_t frames);

    explicit AsioDevice(Dir d) : dir_(d) {}
    ~AsioDevice() { Close(); }
    AsioDevice(const AsioDevice&) = delete;
    AsioDevice& operator=(const AsioDevice&) = delete;

    bool      isOpen() const { return thread_ != nullptr; }
    uint32_t  channels() const { return (uint32_t)infos_.size(); }
    uint32_t  bufferFrames() const { return frames_; }
    uint32_t  sampleRate() const { return (uint32_t)(rate_ + 0.5); }
    PcmFormat format(uint32_t c) const { return fmts_[c]; }

    // Opens the driver and creates its buffers, using its preferred buffer
    // size. Inputs: all channels at the current rate. Outputs: the first two
    // channels, with the driver switched to wantRate. `lost` may be called from
    // any thread when the driver asks for a restart. Returns "" or an error.
    std::wstring Open(const CLSID& clsid, uint32_t wantRate, Process cb, void* user, std::function<void()> lost) {
        Close();
        cb_ = cb; user_ = user; lost_ = std::move(lost);
        ready_ = CreateEventW(nullptr, TRUE, FALSE, nullptr);
        thread_ = (HANDLE)_beginthreadex(nullptr, 0, ThreadMain, this, 0, nullptr);
        if (!thread_) { CloseHandle(ready_); ready_ = nullptr; return L"could not start the driver thread"; }
        Wait(ready_);
        std::wstring err = L"could not create the driver window";
        if (wnd_) Call([&] { err = DoOpen(clsid, wantRate); });
        if (!err.empty()) Close();
        return err;
    }

    bool Start() {
        bool ok = false;
        Call([&] {
            active_ = true;
            ok = drv_ && drv_->start() == ASE_OK;
            if (!ok) active_ = false;
        });
        return ok;
    }

    void Close() {
        if (!thread_) return;
        if (wnd_) {
            Call([&] { DoClose(); });
            PostMessageW(wnd_, WM_CLOSE, 0, 0);
        }
        Wait(thread_);
        CloseHandle(thread_);
        CloseHandle(ready_);
        thread_ = ready_ = nullptr;
        wnd_ = nullptr;
    }

private:
    static const UINT WM_CALL = WM_APP + 1;
    struct Job { std::function<void()>* fn; HANDLE done; };

    Dir dir_;
    Process cb_ = nullptr;
    void* user_ = nullptr;
    std::function<void()> lost_;

    HANDLE thread_ = nullptr, ready_ = nullptr;
    HWND wnd_ = nullptr;

    IASIO* drv_ = nullptr;
    bool haveBuffers_ = false, outputReady_ = false;
    double rate_ = 0;
    uint32_t frames_ = 0;
    std::vector<ASIOBufferInfo> infos_;
    std::vector<PcmFormat> fmts_;
    std::vector<void*> half_[2];
    ASIOCallbacks cbs_{};
    std::atomic<bool> active_{false}, armed_{false};
    std::atomic<int> inFlight_{0};

    // ---- Driver thread -----------------------------------------------------
    // Wait without deadlocking if the driver sends a message to our windows.
    static void Wait(HANDLE h) {
        while (MsgWaitForMultipleObjectsEx(1, &h, INFINITE, QS_SENDMESSAGE, 0) == WAIT_OBJECT_0 + 1) {
            MSG m;
            PeekMessageW(&m, nullptr, 0, 0, PM_NOREMOVE | PM_QS_SENDMESSAGE);
        }
    }

    void Call(std::function<void()> fn) {
        Job j = {&fn, CreateEventW(nullptr, TRUE, FALSE, nullptr)};
        if (PostMessageW(wnd_, WM_CALL, 0, (LPARAM)&j)) Wait(j.done);
        CloseHandle(j.done);
    }

    static LRESULT CALLBACK WndProc(HWND h, UINT msg, WPARAM wp, LPARAM lp) {
        if (msg == WM_CALL) {
            Job* j = (Job*)lp;
            (*j->fn)();
            SetEvent(j->done);
            return 0;
        }
        if (msg == WM_DESTROY) { PostQuitMessage(0); return 0; }
        return DefWindowProcW(h, msg, wp, lp);
    }

    static unsigned __stdcall ThreadMain(void* p) {
        AsioDevice* d = (AsioDevice*)p;
        CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED);
        WNDCLASSW wc = {};
        wc.lpfnWndProc = WndProc;
        wc.hInstance = GetModuleHandleW(nullptr);
        wc.lpszClassName = L"DanteMonitorAsio";
        RegisterClassW(&wc);             // fails harmlessly the second time
        d->wnd_ = CreateWindowExW(0, wc.lpszClassName, L"", WS_OVERLAPPED, 0, 0, 0, 0, nullptr, nullptr, wc.hInstance, nullptr);
        SetEvent(d->ready_);
        if (d->wnd_) {
            MSG m;
            while (GetMessageW(&m, nullptr, 0, 0) > 0) { TranslateMessage(&m); DispatchMessageW(&m); }
        }
        CoUninitialize();
        return 0;
    }

    static PcmFormat FromAsio(ASIOSampleType t) {
        switch (t) {
        case ASIOSTInt16LSB:   return PcmFormat::I16;
        case ASIOSTInt24LSB:   return PcmFormat::I24;
        case ASIOSTInt32LSB:   return PcmFormat::I32;
        case ASIOSTInt32LSB16: return PcmFormat::I32_16;
        case ASIOSTInt32LSB18: return PcmFormat::I32_18;
        case ASIOSTInt32LSB20: return PcmFormat::I32_20;
        case ASIOSTInt32LSB24: return PcmFormat::I32_24;
        case ASIOSTFloat32LSB: return PcmFormat::F32;
        case ASIOSTFloat64LSB: return PcmFormat::F64;
        default:               return PcmFormat::Unsupported;
        }
    }

    std::wstring DoOpen(const CLSID& clsid, uint32_t wantRate) {
        // ASIO quirk: the interface ID is the class ID.
        if (FAILED(CoCreateInstance(clsid, nullptr, CLSCTX_INPROC_SERVER, clsid, (void**)&drv_)) || !drv_) {
            drv_ = nullptr;
            return L"driver did not load";
        }
        if (!drv_->init(wnd_)) {
            char msg[256] = {};
            drv_->getErrorMessage(msg);
            msg[255] = 0;
            std::wstring w;
            for (const char* c = msg; *c; ++c) w += (wchar_t)(unsigned char)*c;
            while (!w.empty() && (w.back() <= L' ' || w.back() == L'.')) w.pop_back();
            return w.empty() ? L"device not available" : w;
        }

        long nIn = 0, nOut = 0;
        if (drv_->getChannels(&nIn, &nOut) != ASE_OK) return L"device not available";
        long n = dir_ == Input ? nIn : std::min(nOut, 2L);
        if (n < 1) return dir_ == Input ? L"driver has no inputs" : L"driver has no outputs";

        ASIOSampleRate sr = 0;
        drv_->getSampleRate(&sr);
        if (wantRate && std::fabs(sr - wantRate) > 1.0) {
            if (drv_->canSampleRate(wantRate) != ASE_OK || drv_->setSampleRate(wantRate) != ASE_OK)
                return L"cannot run at " + std::to_wstring(wantRate) + L" Hz";
            sr = wantRate;
        }
        if (sr < 8000) return L"no sample clock";
        rate_ = sr;

        long mn = 0, mx = 0, pref = 0, gran = 0;
        if (drv_->getBufferSize(&mn, &mx, &pref, &gran) != ASE_OK || pref < 1) return L"no usable buffer size";
        frames_ = (uint32_t)pref;

        infos_.assign(n, ASIOBufferInfo{});
        fmts_.clear();
        for (long c = 0; c < n; ++c) {
            infos_[c].isInput = dir_ == Input ? ASIOTrue : ASIOFalse;
            infos_[c].channelNum = c;
            ASIOChannelInfo ci{};
            ci.channel = c;
            ci.isInput = infos_[c].isInput;
            if (drv_->getChannelInfo(&ci) != ASE_OK) return L"could not read the channel format";
            fmts_.push_back(FromAsio(ci.type));
            if (fmts_.back() == PcmFormat::Unsupported) return L"unsupported sample format";
        }

        self(dir_).store(this);
        cbs_ = dir_ == Input ? MakeCallbacks<Input>() : MakeCallbacks<Output>();
        armed_ = true;
        if (drv_->createBuffers(infos_.data(), n, pref, &cbs_) != ASE_OK) return L"could not create buffers";
        haveBuffers_ = true;
        for (int h = 0; h < 2; ++h) {
            half_[h].clear();
            for (long c = 0; c < n; ++c) {
                half_[h].push_back(infos_[c].buffers[h]);
                if (dir_ == Output) std::memset(infos_[c].buffers[h], 0, frames_ * PcmBytes(fmts_[c]));
            }
        }
        outputReady_ = dir_ == Output && drv_->outputReady() == ASE_OK;
        return L"";
    }

    void DoClose() {
        armed_ = false;
        const bool wasActive = active_.exchange(false);
        if (drv_) {
            if (wasActive) drv_->stop();
            self(dir_).store(nullptr);
            while (inFlight_.load() != 0) Sleep(1);   // a late callback may still be running
            if (haveBuffers_) drv_->disposeBuffers();
            drv_->Release();
        }
        drv_ = nullptr;
        haveBuffers_ = outputReady_ = false;
        infos_.clear();
    }

    // ---- Driver callbacks --------------------------------------------------
    // ASIO callbacks carry no user pointer, so each direction has its own set
    // of functions and its own instance slot.
    static std::atomic<AsioDevice*>& self(Dir d) {
        static std::atomic<AsioDevice*> s[2];
        return s[d];
    }

    void OnSwitch(long half) {
        inFlight_.fetch_add(1);
        if (active_.load() && (half == 0 || half == 1)) {
            cb_(user_, half_[half].data(), frames_);
            if (outputReady_) drv_->outputReady();
        }
        inFlight_.fetch_sub(1);
    }

    void Lost() { if (armed_.load()) lost_(); }

    template <Dir D> static void CbSwitch(long half, ASIOBool) {
        if (AsioDevice* d = self(D).load()) d->OnSwitch(half);
    }
    template <Dir D> static ASIOTime* CbSwitchTime(ASIOTime* t, long half, ASIOBool) {
        if (AsioDevice* d = self(D).load()) d->OnSwitch(half);
        return t;
    }
    template <Dir D> static void CbRate(ASIOSampleRate sr) {
        AsioDevice* d = self(D).load();
        if (d && sr > 0 && std::fabs(sr - d->rate_) > 1.0) d->Lost();
    }
    template <Dir D> static long CbMessage(long sel, long value, void*, double*) {
        switch (sel) {
        case kAsioSelectorSupported:
            return value == kAsioEngineVersion || value == kAsioResetRequest || value == kAsioResyncRequest ||
                   value == kAsioLatenciesChanged;
        case kAsioEngineVersion: return 2;
        case kAsioResetRequest:
            if (AsioDevice* d = self(D).load()) d->Lost();
            return 1;
        case kAsioResyncRequest:             // the FIFO and PI loop absorb it
        case kAsioLatenciesChanged: return 1;
        default: return 0;
        }
    }
    template <Dir D> static ASIOCallbacks MakeCallbacks() {
        ASIOCallbacks c{};
        c.bufferSwitch = CbSwitch<D>;
        c.sampleRateDidChange = CbRate<D>;
        c.asioMessage = CbMessage<D>;
        c.bufferSwitchTimeInfo = CbSwitchTime<D>;
        return c;
    }
};
