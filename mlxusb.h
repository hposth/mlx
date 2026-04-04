#pragma once
#include "mlxlog.h"
#include <cstdint>

#ifdef MLXLIB_EXPORTS
#define MLXLIB_API __declspec(dllexport)
#else
#define MLXLIB_API __declspec(dllimport)
#endif

static constexpr uint32_t MLXUSB_WIRE_SIZE   = 780;
static constexpr uint8_t  MLXUSB_MAGIC_0     = 0xDE;
static constexpr uint8_t  MLXUSB_MAGIC_1     = 0xAD;
static constexpr uint8_t  MLXUSB_VERSION     = 0x01;
static constexpr uint16_t MLXUSB_PAYLOAD_LEN = 770;

#pragma pack(push, 1)
struct mlxusb_wire_t {
    uint8_t  magic[2];      // [0-1]  0xDE 0xAD
    uint8_t  version;       // [2]    0x01
    uint8_t  subpage_id;    // [3]    0 or 1
    uint16_t seq;           // [4-5]  little-endian
    uint16_t length;        // [6-7]  = 770
    uint16_t ta_fp16;       // [8-9]  float16 ambient temp
    uint16_t pixels[384];   // [10-777] raw ADC values
    uint16_t crc;           // [778-779] CRC-16/CCITT over bytes [2-777]
};
#pragma pack(pop)
static_assert(sizeof(mlxusb_wire_t) == 780, "Wire frame size mismatch");

struct mlxusb_frame_t {
    uint16_t pixels[768];   // 32x24 row-major, raw ADC values
    float    ta;            // ambient temperature (C), upcast from float16
    uint16_t seq;           // sequence number of completing subpage
};

extern "C" {
    MLXLIB_API void*        mlxusb_open(void);
    MLXLIB_API void         mlxusb_close(void* handle);
    MLXLIB_API mspRet       mlxusb_start(void* handle);
    MLXLIB_API mspRet       mlxusb_stop(void* handle);
    MLXLIB_API mspRet       mlxusb_dequeue_frame(
                                void*     handle,
                                uint16_t* pixels,
                                float*    ta,
                                uint16_t* seq);
    MLXLIB_API mspRet       mlxusb_last_error(void);
    MLXLIB_API const char*  mlxusb_strerror(mspRet code);
}
