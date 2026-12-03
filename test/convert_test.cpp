// Round-trip and full-scale tests for the ASIO sample format conversion.
#include "../src/sample_convert.h"
#include <cstdio>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); ++fails; } } while (0)

int main() {
    const PcmFormat all[] = {PcmFormat::I16, PcmFormat::I24, PcmFormat::I32, PcmFormat::I32_16, PcmFormat::I32_18,
                             PcmFormat::I32_20, PcmFormat::I32_24, PcmFormat::F32, PcmFormat::F64};
    const float in[] = {0.0f, 0.5f, -0.5f, 0.123456f, -0.987654f, -1.0f, 0.001f};
    const size_t n = sizeof(in) / sizeof(in[0]);
    for (PcmFormat f : all) {
        float src[n * 2], dst[n * 2];
        for (size_t i = 0; i < n; ++i) { src[i * 2] = in[i]; src[i * 2 + 1] = 99.0f; dst[i * 2] = dst[i * 2 + 1] = 7.0f; }
        uint8_t raw[n * 8 + 1];
        raw[n * PcmBytes(f)] = 0xA5;                        // overrun guard
        FloatToPcm(f, src, 2, raw, n);
        CHECK(raw[n * PcmBytes(f)] == 0xA5);
        PcmToFloat(f, raw, dst, 2, n);
        const double tol = PcmBits(f) ? std::ldexp(1.0, 1 - PcmBits(f)) + 1e-7 : 0.0;
        for (size_t i = 0; i < n; ++i) {
            CHECK(std::fabs(dst[i * 2] - in[i]) <= tol);
            CHECK(dst[i * 2 + 1] == 7.0f);                  // stride respected
        }
    }
    // Known bit patterns
    const uint8_t i24[] = {0xFF, 0xFF, 0x7F, 0x00, 0x00, 0x80, 0xFF, 0xFF, 0xFF};
    float o[3];
    PcmToFloat(PcmFormat::I24, i24, o, 1, 3);
    CHECK(o[0] > 0.9999f && o[0] <= 1.0f); CHECK(o[1] == -1.0f); CHECK(o[2] < 0 && o[2] > -1e-6f);
    // Clipping must saturate, not wrap
    const float hot[] = {4.0f, -4.0f, 1.0f};
    int32_t i32[3]; int16_t i16[3];
    FloatToPcm(PcmFormat::I32, hot, 1, i32, 3);
    FloatToPcm(PcmFormat::I16, hot, 1, i16, 3);
    CHECK(i32[0] == INT32_MAX && i32[1] == INT32_MIN && i32[2] == INT32_MAX);
    CHECK(i16[0] == 32767 && i16[1] == -32768 && i16[2] == 32767);
    FloatToPcm(PcmFormat::I32_24, hot, 1, i32, 3);
    CHECK(i32[0] == 8388607 && i32[1] == -8388608);         // sign-extended

    std::printf(fails ? "%d FAILED\n" : "all conversion tests passed\n", fails);
    return fails != 0;
}
