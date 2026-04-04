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
