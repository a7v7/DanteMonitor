// Off-target test: simulate a Dante capture clock and a playback clock that
// differ by `drift` ppm, with bursty WASAPI-like periods, and check the loop
// locks, holds the FIFO at target, never underruns in steady state, and that
// a 1 kHz sine comes out clean.
#define _USE_MATH_DEFINES
#include "../src/monitor_core.h"
#include <cstdio>
#include <cstdlib>
#include <vector>

static int run(double driftPpm, uint32_t capPeriod, uint32_t pbPeriod, double seconds, double jitterMs = 0.0) {
    const double sr = 48000.0;
    StereoRing ring; ring.init(sr);                // 1 s
    DriftResampler rs;
    const uint32_t target = capPeriod + pbPeriod + 96;
    rs.reset(target, sr);

    const double capRate = sr * (1.0 + driftPpm * 1e-6);  // Dante side runs fast/slow
    double tCap = 0, tPb = 0, phase = 0;
    std::vector<float> in(capPeriod * 2), out(pbPeriod * 2);
    std::vector<float> all;
    uint32_t steadyUnderruns = 0;
    double maxPpm = 0, sumPpm = 0; int nPpm = 0;
    double worstFillErr = 0;

    while (tPb < seconds) {
        const double nextCap = tCap + capPeriod / capRate;
        const double nextPb = tPb + pbPeriod / sr;
        const double capEvt = nextCap + jitterMs * 1e-3 * (std::rand() / double(RAND_MAX));
        if (capEvt <= nextPb) {
            tCap = nextCap;
            for (uint32_t i = 0; i < capPeriod; ++i) {
                float s = 0.5f * float(std::sin(phase));
                phase += 2 * M_PI * 1000.0 / capRate;
                in[i * 2] = s; in[i * 2 + 1] = -s;
            }
            ring.write(in.data(), capPeriod, capEvt);
        } else {
            tPb = nextPb;
            uint32_t ur = rs.stats.underruns.load();
            rs.process(ring, out.data(), pbPeriod, 1.0f, tPb);
            if (tPb > 5.0 && rs.stats.underruns.load() != ur) ++steadyUnderruns;
            if (tPb > seconds - 30) {
                double p = rs.stats.ppm.load();
                sumPpm += p; ++nPpm;
                double fe = std::fabs(rs.stats.fillFrames.load() - double(target));
                if (fe > worstFillErr) worstFillErr = fe;
                if (std::fabs(p) > maxPpm) maxPpm = std::fabs(p);
                all.insert(all.end(), out.begin(), out.end());
            }
        }
    }

    // Residual after removing the best-fit 1 kHz sine (in output sample
    // domain the frequency is 1000*(1+drift)/(1+corr)≈1000 Hz, so fit per block).
    double worstRes = 0;
    const size_t N = 4800;
    for (size_t b = 0; b + N <= all.size() / 2; b += N) {
        // Output tone is 1000*(1+corr)/(1+drift) Hz; corr wanders, so
        // search the best-fit frequency per block (+/-3000 ppm).
        auto fit = [&](double f, double& A, double& B) {
            double sc = 0, ss = 0, cc = 0, sx = 0, cx = 0;
            for (size_t i = 0; i < N; ++i) {
                double w = 2 * M_PI * f * i / sr;
                double s = std::sin(w), c = std::cos(w), x = all[(b + i) * 2];
                ss += s * s; cc += c * c; sc += s * c; sx += s * x; cx += c * x;
            }
            double det = ss * cc - sc * sc;
            A = (sx * cc - cx * sc) / det; B = (cx * ss - sx * sc) / det;
            double r = 0;
            for (size_t i = 0; i < N; ++i) {
                double w = 2 * M_PI * f * i / sr;
                double e = all[(b + i) * 2] - (A * std::sin(w) + B * std::cos(w));
                r += e * e;
            }
            return r;
        };
        double lo = 997.0, hi = 1003.0, A, B;
        for (int it = 0; it < 60; ++it) {
            double m1 = lo + (hi - lo) / 3, m2 = hi - (hi - lo) / 3;
            if (fit(m1, A, B) < fit(m2, A, B)) hi = m2; else lo = m1;
        }
        double f = 0.5 * (lo + hi);
        fit(f, A, B);
        double res = 0;
        for (size_t i = 0; i < N; ++i) {
            double w = 2 * M_PI * f * i / sr;
            double e = all[(b + i) * 2] - (A * std::sin(w) + B * std::cos(w));
            res += e * e;
        }
        res = std::sqrt(res / N) / (0.5 / std::sqrt(2.0));
        if (res > worstRes) worstRes = res;
    }
    double resDb = 20 * std::log10(worstRes + 1e-12);
    double meanPpm = sumPpm / nPpm;

    bool ok = steadyUnderruns == 0 && rs.stats.overruns.load() == 0 &&
              std::fabs(meanPpm - driftPpm) < 5.0 + 0.02 * std::fabs(driftPpm) && worstFillErr < pbPeriod + capPeriod &&
              resDb < -60.0;
    std::printf("jit %3.1fms drift %+7.1f ppm cap %4u pb %4u | corr mean %+8.2f ppm max %7.1f | "
                "fill err max %6.1f fr | underruns(ss) %u overruns %u | residual %6.1f dB  %s\n",
                jitterMs, driftPpm, capPeriod, pbPeriod, meanPpm, maxPpm, worstFillErr, steadyUnderruns,
                rs.stats.overruns.load(), resDb, ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}

int main() {
    int fails = 0;
    const double drifts[] = {0.0, 50.0, -50.0, 200.0, -300.0, 1000.0};
    for (double d : drifts) fails += run(d, 480, 480, 300);
    fails += run(80.0, 480, 441, 300);
    fails += run(-120.0, 144, 1056, 300);
    fails += run(25.0, 1024, 256, 300);
    fails += run(60.0, 480, 480, 300, 3.0);     // WASAPI-ish scheduling jitter
    fails += run(-60.0, 480, 144, 300, 4.0);
    std::printf(fails ? "\n%d FAILED\n" : "\nALL PASS\n", fails);
    return fails;
}
