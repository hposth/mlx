#pragma once
#include "mlxusb.h"
#include <cassert>
#include <cstdint>
#include <cstring>   // memcpy/memset — used from Task 5 onward
#include <windows.h> // HANDLE, CRITICAL_SECTION, OVERLAPPED — used from Task 5 onward

// CRC-16/CCITT: polynomial 0x1021, initial value 0xFFFF, no reflection.
// Covers bytes [2..777] of the wire frame (version through last pixel byte).
inline uint16_t mlxusb_crc16(const uint8_t* data, uint32_t len) {
    assert(data != nullptr || len == 0);  // nullptr only valid when len == 0
    uint16_t crc = 0xFFFF;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int j = 0; j < 8; j++)
            crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
    }
    return crc;
}

// Converts an IEEE 754 float16 (half precision) value to float32.
// float16: 1 sign bit, 5 exponent bits (bias=15), 10 mantissa bits.
inline float mlxusb_fp16_to_float(uint16_t h) {
    uint32_t s =  (h & 0x8000u) << 16;
    uint32_t e =  (h & 0x7C00u) >> 10;
    uint32_t m =  (h & 0x03FFu);
    uint32_t f;
    if (e == 0) {
        if (m == 0) {
            f = s;  // signed zero
        } else {
            // Subnormal: normalize
            e = 1;
            while (!(m & 0x400u)) { m <<= 1; e--; }
            m &= 0x3FFu;
            f = s | ((e + 127u - 15u) << 23) | (m << 13);
        }
    } else if (e == 31) {
        f = s | 0x7F800000u | (m << 13);  // Inf or NaN
    } else {
        f = s | ((e + 127u - 15u) << 23) | (m << 13);
    }
    float result;
    memcpy(&result, &f, sizeof(result));
    return result;
}

// Precomputes a lookup table mapping each of the 384 pixels in a subpage
// to its position in the 768-element (32x24) output frame.
// lut[subpage_id][linear_subpage_index] = frame_pixel_index
inline void mlxusb_compute_lut(uint16_t lut[2][384]) {
    int idx[2] = {0, 0};
    for (int row = 0; row < 24; row++) {
        for (int col = 0; col < 32; col++) {
            int sp = (row + col) % 2;
            lut[sp][idx[sp]++] = static_cast<uint16_t>(row * 32 + col);
        }
    }
}

struct MlxRingBuffer {
    static constexpr int SLOTS = 5;  // sentinel strategy: usable capacity = SLOTS-1 = 4 frames

    mlxusb_frame_t slots_[SLOTS];
    int            head_ = 0;   // next write index
    int            tail_ = 0;   // next read index
    CRITICAL_SECTION cs_;

    void init()    { InitializeCriticalSection(&cs_); }
    void destroy() { DeleteCriticalSection(&cs_); }

    // Push a frame. If the buffer is full, the oldest frame is dropped.
    void push(const mlxusb_frame_t& frame) {
        EnterCriticalSection(&cs_);
        slots_[head_] = frame;
        head_ = (head_ + 1) % SLOTS;
        if (head_ == tail_)                     // full: drop oldest
            tail_ = (tail_ + 1) % SLOTS;
        LeaveCriticalSection(&cs_);
    }

    // Pop the oldest frame. Returns false if the buffer is empty.
    bool pop(mlxusb_frame_t& out) {
        EnterCriticalSection(&cs_);
        if (head_ == tail_) {
            LeaveCriticalSection(&cs_);
            return false;
        }
        out  = slots_[tail_];
        tail_ = (tail_ + 1) % SLOTS;
        LeaveCriticalSection(&cs_);
        return true;
    }
};

// Maps mspRet codes to human-readable strings. Kept inline so unit tests can
// call it without linking against mlxlib.dll.
inline const char* mlxusb_strerror_impl(mspRet code) {
    switch (code) {
        case MSP_RET_OK:            return "OK";
        case MSP_RET_ERROR:         return "USB error or device not found";
        case MSP_RET_TIMEOUT:       return "Timeout";
        case MSP_RET_INVALID_PARAM: return "Invalid parameter (null handle or buffer)";
        case MSP_RET_NOT_SUPPORTED: return "Not supported";
        case MSP_RET_NO_MEMORY:     return "Out of memory";
        case MSP_RET_BUSY:          return "No frame available";
        case MSP_RET_UNKNOWN_ERROR: return "Unknown error";
        default:                    return "Unrecognized error code";
    }
}

// Assembles pairs of interleaved subpages into complete mlxusb_frame_t frames.
// Validates magic, CRC, and sequence continuity; drops corrupt or out-of-order packets.
struct FrameAssembler {
    uint16_t lut_[2][384];
    uint8_t  subpage_buf_[2][MLXUSB_WIRE_SIZE];
    bool     subpage_valid_[2];
    uint16_t last_seq_;
    bool     first_packet_;

    void init() {
        mlxusb_compute_lut(lut_);
        subpage_valid_[0] = subpage_valid_[1] = false;
        first_packet_ = true;
        last_seq_     = 0;
    }

    void process(const uint8_t* buf, MlxRingBuffer& ring) {
        const mlxusb_wire_t* wire = reinterpret_cast<const mlxusb_wire_t*>(buf);

        if (wire->magic[0] != MLXUSB_MAGIC_0 || wire->magic[1] != MLXUSB_MAGIC_1)
            return;

        uint16_t computed = mlxusb_crc16(buf + 2, 776);
        if (computed != wire->crc)
            return;

        uint8_t sp = wire->subpage_id;
        if (sp > 1) return;

        if (!first_packet_) {
            uint16_t expected = static_cast<uint16_t>(last_seq_ + 1u);
            if (wire->seq != expected)
                subpage_valid_[0] = subpage_valid_[1] = false;
        }
        first_packet_ = false;
        last_seq_     = wire->seq;

        memcpy(subpage_buf_[sp], buf, MLXUSB_WIRE_SIZE);
        subpage_valid_[sp] = true;

        if (subpage_valid_[0] && subpage_valid_[1]) {
            mlxusb_frame_t frame;
            frame.seq = wire->seq;
            frame.ta  = mlxusb_fp16_to_float(wire->ta_fp16);
            for (int s = 0; s < 2; s++) {
                const mlxusb_wire_t* sw =
                    reinterpret_cast<const mlxusb_wire_t*>(subpage_buf_[s]);
                for (int i = 0; i < 384; i++)
                    frame.pixels[lut_[s][i]] = sw->pixels[i];
            }
            ring.push(frame);
            subpage_valid_[0] = subpage_valid_[1] = false;
        }
    }
};
