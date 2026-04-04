#include "pch.h"
#include "mlxusb.h"
#include "mlxusb_impl.h"
#include <winusb.h>
#include <setupapi.h>
#include <cfgmgr32.h>
#include <string>

#pragma comment(lib, "winusb.lib")
#pragma comment(lib, "setupapi.lib")

static constexpr uint16_t TARGET_VID  = 0x303A;
static constexpr uint16_t TARGET_PID  = 0x4001;
static constexpr uint8_t  BULK_IN_EP  = 0x81;
static constexpr int      N_TRANSFERS = 3;

static thread_local mspRet tl_last_error = MSP_RET_OK;

// ─── Internal driver class ───────────────────────────────────────────────────

struct MlxUsbDriver {
    HANDLE                  device_  = INVALID_HANDLE_VALUE;
    WINUSB_INTERFACE_HANDLE winusb_  = nullptr;
    MlxRingBuffer           ring_;
    FrameAssembler          assembler_;

    struct Slot {
        uint8_t    buf[MLXUSB_WIRE_SIZE];
        OVERLAPPED ov          = {};
        ULONG      transferred = 0;
    } slots_[N_TRANSFERS];

    HANDLE stop_event_             = nullptr;
    HANDLE thread_                 = nullptr;
    HANDLE io_events_[N_TRANSFERS] = {};
    bool   error_                  = false;

    bool open();
    void close();

private:
    static DWORD WINAPI reader_thread(LPVOID param);
    void run();
};

// ─── Device enumeration ──────────────────────────────────────────────────────

bool MlxUsbDriver::open() {
    char match[32];
    snprintf(match, sizeof(match), "vid_%04x&pid_%04x", TARGET_VID, TARGET_PID);

    // Enumerate all present WinUSB device interfaces
    GUID winusb_guid = {0xDEE824EF, 0x729B, 0x4A0E,
                        {0x9C, 0x14, 0xB7, 0x11, 0x7D, 0x33, 0xA8, 0x17}};
    HDEVINFO di = SetupDiGetClassDevs(&winusb_guid, nullptr, nullptr,
                                      DIGCF_PRESENT | DIGCF_DEVICEINTERFACE);
    if (di == INVALID_HANDLE_VALUE) {
        tl_last_error = MSP_RET_ERROR;
        return false;
    }

    bool found = false;
    for (DWORD i = 0; ; i++) {
        SP_DEVICE_INTERFACE_DATA id = {};
        id.cbSize = sizeof(id);
        if (!SetupDiEnumDeviceInterfaces(di, nullptr, &winusb_guid, i, &id))
            break;

        DWORD needed = 0;
        SetupDiGetDeviceInterfaceDetail(di, &id, nullptr, 0, &needed, nullptr);
        auto* detail = reinterpret_cast<SP_DEVICE_INTERFACE_DETAIL_DATA*>(
            new uint8_t[needed]);
        detail->cbSize = sizeof(SP_DEVICE_INTERFACE_DETAIL_DATA);
        if (!SetupDiGetDeviceInterfaceDetail(di, &id, detail, needed,
                                             nullptr, nullptr)) {
            delete[] reinterpret_cast<uint8_t*>(detail);
            continue;
        }

        std::string path(detail->DevicePath);
        delete[] reinterpret_cast<uint8_t*>(detail);

        // Match VID/PID substring in device path (always lower-case on Windows)
        std::string lower = path;
        for (auto& c : lower) c = static_cast<char>(tolower(static_cast<unsigned char>(c)));
        if (lower.find(match) == std::string::npos)
            continue;

        device_ = CreateFileA(path.c_str(),
            GENERIC_READ | GENERIC_WRITE,
            FILE_SHARE_READ | FILE_SHARE_WRITE,
            nullptr, OPEN_EXISTING,
            FILE_FLAG_OVERLAPPED, nullptr);
        if (device_ == INVALID_HANDLE_VALUE) {
            tl_last_error = MSP_RET_ERROR;
            SetupDiDestroyDeviceInfoList(di);
            return false;
        }

        if (!WinUsb_Initialize(device_, &winusb_)) {
            CloseHandle(device_);
            device_ = INVALID_HANDLE_VALUE;
            tl_last_error = MSP_RET_ERROR;
            SetupDiDestroyDeviceInfoList(di);
            return false;
        }

        found = true;
        break;
    }

    SetupDiDestroyDeviceInfoList(di);

    if (!found) {
        tl_last_error = MSP_RET_ERROR;
        return false;
    }

    ring_.init();
    assembler_.init();
    return true;
}

void MlxUsbDriver::close() {
    if (winusb_) { WinUsb_Free(winusb_); winusb_ = nullptr; }
    if (device_ != INVALID_HANDLE_VALUE) {
        CloseHandle(device_);
        device_ = INVALID_HANDLE_VALUE;
    }
    ring_.destroy();
}

// ─── Reader thread (stubs — implemented in Task 8) ──────────────────────────

DWORD WINAPI MlxUsbDriver::reader_thread(LPVOID param) {
    static_cast<MlxUsbDriver*>(param)->run();
    return 0;
}

void MlxUsbDriver::run() { /* Task 8 */ }

// ─── C API ───────────────────────────────────────────────────────────────────

extern "C" {

MLXLIB_API void* mlxusb_open(void) {
    auto* drv = new MlxUsbDriver();
    if (!drv->open()) {
        delete drv;
        return nullptr;
    }
    return drv;
}

MLXLIB_API void mlxusb_close(void* handle) {
    if (!handle) return;
    auto* drv = static_cast<MlxUsbDriver*>(handle);
    drv->close();
    delete drv;
}

MLXLIB_API mspRet mlxusb_start(void* /*handle*/) {
    return MSP_RET_OK;  // implemented in Task 8
}

MLXLIB_API mspRet mlxusb_stop(void* /*handle*/) {
    return MSP_RET_OK;  // implemented in Task 8
}

MLXLIB_API mspRet mlxusb_dequeue_frame(
        void* /*handle*/, uint16_t* /*pixels*/, float* /*ta*/, uint16_t* /*seq*/) {
    return MSP_RET_BUSY;  // implemented in Task 9
}

MLXLIB_API mspRet mlxusb_last_error(void) {
    return tl_last_error;
}

MLXLIB_API const char* mlxusb_strerror(mspRet code) {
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

} // extern "C"
