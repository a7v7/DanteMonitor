// sample_convert.h - conversion between ASIO driver sample formats and float.
//
// Little-endian formats only (all an x86/x64/ARM64 Windows driver uses in
// practice). Platform independent so it can be unit tested (see test/).
#pragma once
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

enum class PcmFormat {
    Unsupported,
    I16, I24, I32,                    // packed, full scale
    I32_16, I32_18, I32_20, I32_24,   // right-aligned in a 32-bit word
    F32, F64,
};

inline int PcmBits(PcmFormat f) {     // significant bits of integer formats
    switch (f) {
    case PcmFormat::I16: case PcmFormat::I32_16: return 16;
    case PcmFormat::I32_18: return 18;
    case PcmFormat::I32_20: return 20;
    case PcmFormat::I24: case PcmFormat::I32_24: return 24;
    case PcmFormat::I32: return 32;
    default: return 0;
    }
}

inline size_t PcmBytes(PcmFormat f) {
    switch (f) {
    case PcmFormat::Unsupported: return 0;
    case PcmFormat::I16: return 2;
    case PcmFormat::I24: return 3;
    case PcmFormat::F64: return 8;
    default: return 4;
    }
}

// One contiguous driver channel -> every `stride`-th element of dst.
inline void PcmToFloat(PcmFormat f, const void* src, float* dst, size_t stride, size_t n) {
    const uint8_t* p = (const uint8_t*)src;
    const size_t bytes = PcmBytes(f);
    const double scale = std::ldexp(1.0, 1 - PcmBits(f));
    for (size_t i = 0; i < n; ++i, p += bytes, dst += stride) {
        switch (f) {
        case PcmFormat::F32: { float v; std::memcpy(&v, p, 4); *dst = v; break; }
        case PcmFormat::F64: { double v; std::memcpy(&v, p, 8); *dst = float(v); break; }
        case PcmFormat::I16: { int16_t v; std::memcpy(&v, p, 2); *dst = float(v * scale); break; }
        case PcmFormat::I24: {
            int32_t v = int32_t(uint32_t(p[0]) << 8 | uint32_t(p[1]) << 16 | uint32_t(p[2]) << 24) >> 8;
            *dst = float(v * scale);
            break;
        }
        case PcmFormat::Unsupported: *dst = 0.0f; break;
        default: { int32_t v; std::memcpy(&v, p, 4); *dst = float(v * scale); break; }
        }
    }
}

// Every `stride`-th element of src -> one contiguous driver channel. Integer
// formats clip at full scale.
inline void FloatToPcm(PcmFormat f, const float* src, size_t stride, void* dst, size_t n) {
    uint8_t* p = (uint8_t*)dst;
    const size_t bytes = PcmBytes(f);
    const double full = std::ldexp(1.0, PcmBits(f) - 1);
    for (size_t i = 0; i < n; ++i, p += bytes, src += stride) {
        if (f == PcmFormat::F32) { std::memcpy(p, src, 4); continue; }
        if (f == PcmFormat::F64) { double v = *src; std::memcpy(p, &v, 8); continue; }
        if (f == PcmFormat::Unsupported) return;
        double s = std::floor(double(*src) * full + 0.5);
        if (!(s > -full)) s = -full;          // also catches NaN
        if (s > full - 1.0) s = full - 1.0;
        const int32_t v = int32_t(s);
        std::memcpy(p, &v, bytes);            // little endian: low bytes first
    }
}
