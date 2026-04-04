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
    static DWORD WINAPI reader_thread(LPVOID param);  // CreateThread callback

private:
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

// ─── Reader thread ───────────────────────────────────────────────────────────

DWORD WINAPI MlxUsbDriver::reader_thread(LPVOID param) {
    static_cast<MlxUsbDriver*>(param)->run();
    return 0;
}

void MlxUsbDriver::run() {
    // Queue all N_TRANSFERS reads before entering the wait loop
    for (int i = 0; i < N_TRANSFERS; i++) {
        memset(&slots_[i].ov, 0, sizeof(OVERLAPPED));
        slots_[i].ov.hEvent = io_events_[i];
        WinUsb_ReadPipe(winusb_, BULK_IN_EP,
                        slots_[i].buf, MLXUSB_WIRE_SIZE,
                        &slots_[i].transferred, &slots_[i].ov);
        // ERROR_IO_PENDING is expected and normal
    }

    HANDLE wait_handles[N_TRANSFERS + 1];
    for (int i = 0; i < N_TRANSFERS; i++) wait_handles[i] = io_events_[i];
    wait_handles[N_TRANSFERS] = stop_event_;

    while (true) {
        DWORD w = WaitForMultipleObjects(
            N_TRANSFERS + 1, wait_handles, FALSE, INFINITE);

        if (w == WAIT_OBJECT_0 + N_TRANSFERS)
            break;  // stop event signalled

        if (w < WAIT_OBJECT_0 || w >= WAIT_OBJECT_0 + N_TRANSFERS) {
            error_ = true;
            break;
        }

        int i = static_cast<int>(w - WAIT_OBJECT_0);
        ULONG transferred = 0;
        BOOL ok = GetOverlappedResult(device_, &slots_[i].ov, &transferred, FALSE);
        if (!ok || transferred != MLXUSB_WIRE_SIZE) {
            error_ = true;
            break;
        }

        assembler_.process(slots_[i].buf, ring_);

        // Re-queue this slot immediately to keep N transfers in flight
        ResetEvent(io_events_[i]);
        memset(&slots_[i].ov, 0, sizeof(OVERLAPPED));
        slots_[i].ov.hEvent = io_events_[i];
        WinUsb_ReadPipe(winusb_, BULK_IN_EP,
                        slots_[i].buf, MLXUSB_WIRE_SIZE,
                        &slots_[i].transferred, &slots_[i].ov);
    }
}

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

MLXLIB_API mspRet mlxusb_start(void* handle) {
    if (!handle) { tl_last_error = MSP_RET_INVALID_PARAM; return MSP_RET_INVALID_PARAM; }
    auto* drv = static_cast<MlxUsbDriver*>(handle);

    drv->stop_event_ = CreateEvent(nullptr, TRUE, FALSE, nullptr);
    for (int i = 0; i < N_TRANSFERS; i++)
        drv->io_events_[i] = CreateEvent(nullptr, TRUE, FALSE, nullptr);

    drv->thread_ = CreateThread(nullptr, 0,
        MlxUsbDriver::reader_thread, drv, 0, nullptr);
    if (!drv->thread_) {
        tl_last_error = MSP_RET_ERROR;
        return MSP_RET_ERROR;
    }
    return MSP_RET_OK;
}

MLXLIB_API mspRet mlxusb_stop(void* handle) {
    if (!handle) { tl_last_error = MSP_RET_INVALID_PARAM; return MSP_RET_INVALID_PARAM; }
    auto* drv = static_cast<MlxUsbDriver*>(handle);
    if (!drv->thread_) return MSP_RET_OK;

    CancelIoEx(drv->device_, nullptr);  // unblock pending overlapped reads
    SetEvent(drv->stop_event_);
    WaitForSingleObject(drv->thread_, INFINITE);

    CloseHandle(drv->thread_);      drv->thread_      = nullptr;
    CloseHandle(drv->stop_event_);  drv->stop_event_  = nullptr;
    for (int i = 0; i < N_TRANSFERS; i++) {
        CloseHandle(drv->io_events_[i]);
        drv->io_events_[i] = nullptr;
    }
    return MSP_RET_OK;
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
