// monitor_core.h - lock-free stereo FIFO + drift-correcting resampler.
//
// The capture device (Dante DVS, PTP clock) and the playback device (laptop
// codec / USB interface, own crystal) run on unrelated clocks. The capture
// callback pushes stereo frames into an SPSC ring; the playback callback pulls
// them through a 4-point Hermite interpolator whose step (input frames per
// output frame) is trimmed by a PI loop that holds the FIFO fill at a target.
// Same idea as a UAC2 async feedback endpoint, just done on the host side.
//
// Platform independent so it can be unit tested off-target (see test/).
#pragma once
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <algorithm>
#include <vector>

// ---------------------------------------------------------------------------
// Single-producer / single-consumer ring of interleaved stereo float frames.
// ---------------------------------------------------------------------------
class StereoRing {
public:
    void init(uint32_t minFrames) {
        uint32_t c = 1;
        while (c < minFrames) c <<= 1;
        cap_ = c;
        mask_ = c - 1;
        buf_.assign(size_t(c) * 2, 0.0f);
        w_.store(0, std::memory_order_relaxed);
        r_.store(0, std::memory_order_relaxed);
        lastW_.store(0); lastN_.store(0); lastT_.store(0.0);
    }
    uint32_t capacity() const { return cap_; }

    // Either side.
    uint32_t available() const {
        return w_.load(std::memory_order_acquire) - r_.load(std::memory_order_acquire);
    }

    // Producer only. Returns frames written (drops the excess if full).
    // `nowSec` timestamps the burst so the consumer can estimate a
    // continuous (un-quantized) fill level between bursts.
    uint32_t write(const float* frames, uint32_t n, double nowSec) {
        uint32_t w = w_.load(std::memory_order_relaxed);
        uint32_t r = r_.load(std::memory_order_acquire);
        uint32_t space = cap_ - (w - r);
        if (n > space) n = space;
        for (uint32_t i = 0; i < n; ++i) {
            uint32_t idx = (w + i) & mask_;
            buf_[idx * 2 + 0] = frames[i * 2 + 0];
            buf_[idx * 2 + 1] = frames[i * 2 + 1];
        }
        w_.store(w + n, std::memory_order_release);
        // seqlock-publish {write index, burst size, time}
        uint32_t q = seq_.load(std::memory_order_relaxed);
        seq_.store(q + 1, std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_release);
        lastW_.store(w + n, std::memory_order_relaxed);
        lastN_.store(n, std::memory_order_relaxed);
        lastT_.store(nowSec, std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_release);
        seq_.store(q + 2, std::memory_order_release);
        return n;
    }

    // Consumer: fill level treating the producer as a continuous stream
    // delayed by one burst: fill = (w_last - n_last + elapsed*rate) - r.
    // Removes the burst-size quantization from the controller's view.
    double continuousFill(double nowSec, double rate) const {
        uint32_t w, n; double t; uint32_t q0, q1;
        do {
            q0 = seq_.load(std::memory_order_acquire);
            w = lastW_.load(std::memory_order_relaxed);
            n = lastN_.load(std::memory_order_relaxed);
            t = lastT_.load(std::memory_order_relaxed);
            std::atomic_thread_fence(std::memory_order_acquire);
            q1 = seq_.load(std::memory_order_relaxed);
        } while ((q0 & 1) || q0 != q1);
        double e = (nowSec - t) * rate;
        if (e < 0) e = 0;
        if (e > n) e = n;
        return double(int32_t(w - r_.load(std::memory_order_relaxed))) - double(n) + e;
    }

    // Consumer only: raw access used by the resampler (read index is
    // committed once per callback).
    uint32_t readIndex() const { return r_.load(std::memory_order_relaxed); }
    const float* frameAt(uint32_t index) const { return &buf_[size_t(index & mask_) * 2]; }
    void commitRead(uint32_t newReadIndex) { r_.store(newReadIndex, std::memory_order_release); }
    void skip(uint32_t n) { commitRead(readIndex() + n); }

private:
    std::vector<float> buf_;
    uint32_t cap_ = 0, mask_ = 0;
    std::atomic<uint32_t> w_{0}, r_{0};
    std::atomic<uint32_t> seq_{0}, lastW_{0}, lastN_{0};
    std::atomic<double>   lastT_{0.0};
};

// ---------------------------------------------------------------------------
// Drift-correcting resampler. Lives entirely on the playback thread; the
// stats block is atomics so the UI thread can read it.
// ---------------------------------------------------------------------------
struct DriftStats {
    std::atomic<float>    fillFrames{0};   // smoothed FIFO fill
    std::atomic<float>    ppm{0};          // current step correction, ppm
    std::atomic<uint32_t> underruns{0};
    std::atomic<uint32_t> overruns{0};
    std::atomic<bool>     locked{false};   // primed and running
};

class DriftResampler {
public:
    static constexpr double kMaxCorrection = 0.002;   // +/-2000 ppm (~3.5 cents)

    // targetFrames: FIFO level to regulate to (in capture-rate frames).
    void reset(uint32_t targetFrames, double sampleRate) {
        target_ = initialTarget_ = targetFrames;
        firstLockT_ = -1.0;
        sr_ = sampleRate;
        std::memset(h_, 0, sizeof(h_));
        frac_ = 0.0;
        step_ = 1.0;
        integ_ = 0.0;
        fillAvg_ = double(targetFrames);
        primed_ = false;
        // Plant: d(fill)/dt = sr * (rateIn - step)  -> integrator with gain G = sr.
        // Choose a critically damped PI with loop bandwidth ~0.01 Hz so the
        // correction is slow and inaudible.
        const double G = sr_;
        const double wn = 0.04;            // rad/s (~25 s time constant)
        kp_ = 2.0 * wn / G;                // zeta = 1
        ki_ = wn * wn / G;
        stats.locked.store(false);
        stats.ppm.store(0);
        stats.fillFrames.store(0);
    }

    uint32_t target() const { return target_; }

    // Fill `out` (interleaved stereo, n frames) from the ring.
    // nowSec: same clock the producer passes to StereoRing::write().
    void process(StereoRing& ring, float* out, uint32_t n, float gain, double nowSec) {
        uint32_t avail = ring.available();
        double fillNow = ring.continuousFill(nowSec, sr_);

        if (!primed_) {
            if (fillNow < double(target_) || avail < 4) {
                std::memset(out, 0, sizeof(float) * n * 2);
                return;
            }
            uint32_t excess = uint32_t(fillNow - double(target_));
            if (excess > avail) excess = avail;
            ring.skip(excess);               // start exactly at target
            avail -= excess;
            fillNow -= excess;
            primed_ = true;
            if (firstLockT_ < 0) firstLockT_ = nowSec;
            fillAvg_ = fillNow;
            integ_ = 0.0;
            frac_ = 0.0;
            std::memset(h_, 0, sizeof(h_));
            stats.locked.store(true);
        }

        // Way over target (start-up backlog from the capture driver, or the
        // playback side stalled): the PI loop can only drain ~100 frames/s,
        // so skip the excess in one go instead.
        // During the first seconds after lock be strict: drivers often dump
        // a burst of buffered audio right after start.
        const bool settling = firstLockT_ < 0 || nowSec - firstLockT_ < 3.0;
        const double slack = settling ? std::max(double(target_) * 0.5, 0.005 * sr_)
                                      : std::max(double(target_), 0.05 * sr_);   // >= 50 ms
        if (fillNow > double(target_) + slack || avail > ring.capacity() - 64) {
            uint32_t excess = uint32_t(std::max(0.0, fillNow - double(target_)));
            if (excess > avail) excess = avail;
            ring.skip(excess);
            avail -= excess;
            fillNow -= excess;
            fillAvg_ = fillNow;
            integ_ = 0.0;
            if (!settling) stats.overruns.fetch_add(1);
        }

        // ---- PI loop on the smoothed, de-quantized fill level ----
        if (fillNow < 0) fillNow = 0;
        const double dt = double(n) / sr_;
        const double alpha = 1.0 - std::exp(-dt / 2.0);  // 2 s EMA
        fillAvg_ += alpha * (fillNow - fillAvg_);
        const double err = fillAvg_ - double(target_);   // + => too full => consume faster
        integ_ += err * dt;
        const double iLim = kMaxCorrection / ki_;
        if (integ_ > iLim) integ_ = iLim;
        if (integ_ < -iLim) integ_ = -iLim;
        double corr = kp_ * err + ki_ * integ_;
        if (corr > kMaxCorrection) corr = kMaxCorrection;
        if (corr < -kMaxCorrection) corr = -kMaxCorrection;
        step_ = 1.0 + corr;

        // ---- Hermite interpolation ----
        uint32_t ri = ring.readIndex();
        uint32_t left = avail;
        uint32_t i = 0;
        for (; i < n; ++i) {
            const float t = float(frac_);
            for (int c = 0; c < 2; ++c) {
                const float xm1 = h_[0][c], x0 = h_[1][c], x1 = h_[2][c], x2 = h_[3][c];
                const float c1 = 0.5f * (x1 - xm1);
                const float c2 = xm1 - 2.5f * x0 + 2.0f * x1 - 0.5f * x2;
                const float c3 = 0.5f * (x2 - xm1) + 1.5f * (x0 - x1);
                out[i * 2 + c] = gain * (((c3 * t + c2) * t + c1) * t + x0);
            }
            frac_ += step_;
            bool starved = false;
            while (frac_ >= 1.0) {
                frac_ -= 1.0;
                if (left == 0) { starved = true; break; }
                const float* f = ring.frameAt(ri++);
                --left;
                std::memmove(h_[0], h_[1], sizeof(float) * 6);
                h_[3][0] = f[0];
                h_[3][1] = f[1];
            }
            if (starved) { ++i; break; }
        }
        ring.commitRead(ri);

        if (i < n) {                         // underrun: silence and re-prime
            std::memset(out + i * 2, 0, sizeof(float) * (n - i) * 2);
            primed_ = false;
            stats.locked.store(false);
            // Starved: the devices' scheduling is burstier than the preset
            // assumed. Grow the target a little (up to 3x) so it settles.
            const uint32_t grow = std::max<uint32_t>(48, initialTarget_ / 8);
            target_ = std::min(target_ + grow, initialTarget_ * 3);
            // Don't count the start-up transient as a dropout.
            if (nowSec - firstLockT_ > 1.0) stats.underruns.fetch_add(1);
        }

        stats.fillFrames.store(float(fillAvg_));
        stats.ppm.store(float(corr * 1e6));
    }

    DriftStats stats;

private:
    float h_[4][2] = {};
    double frac_ = 0, step_ = 1, integ_ = 0, fillAvg_ = 0;
    double kp_ = 0, ki_ = 0, sr_ = 48000;
    uint32_t target_ = 960, initialTarget_ = 960;
    double firstLockT_ = -1.0;
    bool primed_ = false;
};

// ---------------------------------------------------------------------------
// Peak meter accumulator: audio thread pushes, UI thread takes-and-clears.
// ---------------------------------------------------------------------------
class PeakAccum {
public:
    void push(float v) {
        float cur = v_.load(std::memory_order_relaxed);
        while (v > cur && !v_.compare_exchange_weak(cur, v, std::memory_order_relaxed)) {}
    }
    float take() { return v_.exchange(0.0f, std::memory_order_relaxed); }
private:
    std::atomic<float> v_{0.0f};
};
