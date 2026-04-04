#pragma once
#include "mlxusb.h"
#include <cstdint>
#include <cstring>
#include <windows.h>

// CRC-16/CCITT: polynomial 0x1021, initial value 0xFFFF, no reflection.
// Covers bytes [2..777] of the wire frame (version through last pixel byte).
inline uint16_t mlxusb_crc16(const uint8_t* data, uint32_t len) {
    uint16_t crc = 0xFFFF;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int j = 0; j < 8; j++)
            crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
    }
    return crc;
}
