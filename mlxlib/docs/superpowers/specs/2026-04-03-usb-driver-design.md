# mlxusb Driver Design

**Date:** 2026-04-03
**Project:** mlxlib (Windows DLL)
**Target device:** ESP32-S3 + MLX90640 thermal camera
**USB class:** WinUSB / Vendor-specific (MS OS 2.0 descriptors)
**VID/PID:** `0x303A` / `0x4001`

---

## 1. Overview

`mlxusb` is a host-side Windows USB driver implemented as a C++ class inside `mlxlib.dll`. It streams thermal image frames from an ESP32-S3 running CherryUSB in WinUSB device mode, and exposes a P/Invoke-compatible C API for consumption by a C# display application.

The driver continuously reads bulk IN transfers on endpoint `0x81`, assembles pairs of interleaved subpages into complete 32×24 thermal frames, and places them into a ring buffer. The C# render loop dequeues frames at its own pace.

---

## 2. Frame Protocol

### 2.1 Wire Format (per subpage transfer, 780 bytes total)

```
┌────────────────────────────────────────────────────────┐
│ HEADER (8 bytes)                                       │
│  [0–1]  Magic:      0xDE 0xAD        (2 bytes)        │
│  [2]    Version:    0x01              (1 byte)         │
│  [3]    Subpage ID: 0 or 1            (1 byte)         │
│  [4–5]  Sequence:   uint16_t LE       (2 bytes)       │
│  [6–7]  Length:     uint16_t LE = 770 (2 bytes)       │
├────────────────────────────────────────────────────────┤
│ PAYLOAD (770 bytes)                                    │
│  [8–9]    Ta:   float16 LE            (2 bytes)       │
│  [10–777] 384 × uint16_t raw ADC, LE  (768 bytes)     │
├────────────────────────────────────────────────────────┤
│ TRAILER (2 bytes)                                      │
│  [778–779]  CRC-16/CCITT over bytes [2–777]           │
└────────────────────────────────────────────────────────┘
Total: 780 bytes
```

- **Magic** (2 bytes): sync marker `0xDE 0xAD`. Not included in CRC.
- **Version** (1 byte): protocol version, currently `0x01`.
- **Subpage ID** (1 byte): `0` or `1`, indicating which checkerboard half this transfer contains.
- **Sequence** (uint16_t LE): monotonically incrementing counter per subpage. Rolls over at 65535. Used to detect dropped frames.
- **Length** (uint16_t LE): payload length in bytes, always `770` in version 1.
- **Ta** (float16 LE): ambient temperature in °C, computed by the firmware from the MLX90640 PTAT sensor. Upcast to `float32` by the driver before storage.
- **Pixel data** (384 × uint16_t LE): raw ADC values for the 384 pixels belonging to this subpage. Temperature conversion is performed on the host using calibration coefficients from the sensor EEPROM.
- **CRC-16/CCITT** (uint16_t LE): computed over bytes `[2–777]` (Version through last pixel byte).

### 2.2 Transfer sizing

780 bytes / 512 bytes (USB HS MPS) = 1 remainder 268. Not a multiple of MPS, so no Zero Length Packet (ZLP) is required.

### 2.3 Full frame assembly

The MLX90640 uses a chess-board interleaved measurement pattern. A complete 32×24 frame requires two consecutive subpages:

- **Subpage 0**: pixels where `(row + col) % 2 == 0`
- **Subpage 1**: pixels where `(row + col) % 2 == 1`

The driver precomputes a lookup table `subpage_lut[2][384]` mapping each linear subpage pixel index to its position in the 768-element output frame.

### 2.4 Firmware note

The current firmware (`mlx_dc_winusb2.c`) sends `835 × sizeof(uint16_t) = 1670 bytes` per transfer — a raw ADC buffer without a header. The firmware must be updated to match this wire format before the host driver will function correctly.

---

## 3. Architecture

```
┌─────────────────────────────────────────────────────────────────┐
│  mlxlib.dll                                                     │
│                                                                 │
│  ┌──────────┐   780B reads   ┌─────────────┐                  │
│  │  WinUSB  │ ─────────────► │   Reader    │                  │
│  │  Handle  │                │   Thread    │                  │
│  └──────────┘                └──────┬──────┘                  │
│                                     │ validated subpage         │
│                              ┌──────▼──────┐                  │
│                              │   Assembler  │ merges 0+1       │
│                              │  (stateful)  │ → full frame     │
│                              └──────┬──────┘                  │
│                                     │ complete frame            │
│                              ┌──────▼──────┐                  │
│                              │ Ring Buffer  │ 4 slots          │
│                              │ CRITICAL_    │ oldest dropped   │
│                              │ SECTION      │ when full        │
│                              └──────┬──────┘                  │
│                                     │                           │
│            extern "C" API ──────────┘                          │
└─────────────────────────────────────────────────────────────────┘
                │  P/Invoke
┌───────────────▼───────────────────────────────────────────────┐
│  C# Application                                               │
│  Render timer calls mlxusb_dequeue_frame() at its own pace    │
└───────────────────────────────────────────────────────────────┘
```

### 3.1 Units

| Unit | Responsibility |
|------|----------------|
| `WinUsbDevice` | Open device via SetupAPI + VID/PID, initialize WinUSB handle, set pipe timeout policy, issue raw `WinUsb_ReadPipe` calls |
| `FrameAssembler` | Validate magic and CRC, store subpages, detect sequence gaps, merge checkerboard into complete frames |
| `FrameRingBuffer` | Thread-safe 4-slot circular buffer of `mlxusb_frame_t`; drops oldest frame on overflow |
| C API | Thin `extern "C"` wrapper around the `mlxusb` class; all types are P/Invoke safe |

### 3.2 Assembled frame structure

```cpp
struct mlxusb_frame_t {
    uint16_t pixels[768];  // 32x24 row-major, raw ADC values
    float    ta;           // ambient temperature (°C), upcast from float16
    uint16_t seq;          // sequence number of the completing subpage
};
```

### 3.3 New files

| File | Purpose |
|------|---------|
| `mlxusb.h` | `mlxusb` class definition + `extern "C"` API declarations |
| `mlxusb.cpp` | Full implementation |

---

## 4. C API

### 4.1 Declarations

```c
extern "C" {
    MLXLIB_API void*       mlxusb_open(void);
    MLXLIB_API void        mlxusb_close(void* handle);
    MLXLIB_API mspRet      mlxusb_start(void* handle);
    MLXLIB_API mspRet      mlxusb_stop(void* handle);
    MLXLIB_API mspRet      mlxusb_dequeue_frame(
                               void*     handle,
                               uint16_t* pixels,
                               float*    ta,
                               uint16_t* seq);
    MLXLIB_API mspRet      mlxusb_last_error(void);
    MLXLIB_API const char* mlxusb_strerror(mspRet code);
}
```

### 4.2 C# P/Invoke declarations

```csharp
[DllImport("mlxlib.dll")] static extern IntPtr mlxusb_open();
[DllImport("mlxlib.dll")] static extern void   mlxusb_close(IntPtr handle);
[DllImport("mlxlib.dll")] static extern byte   mlxusb_start(IntPtr handle);
[DllImport("mlxlib.dll")] static extern byte   mlxusb_stop(IntPtr handle);
[DllImport("mlxlib.dll")]
static extern byte mlxusb_dequeue_frame(
    IntPtr handle, ushort[] pixels, out float ta, out ushort seq);
[DllImport("mlxlib.dll")] static extern byte   mlxusb_last_error();
[DllImport("mlxlib.dll", CharSet = CharSet.Ansi)]
static extern string mlxusb_strerror(byte code);
```

### 4.3 Return codes (reuses `eMspRet` from `mlxlog.h`)

| Code | Meaning at this API |
|------|---------------------|
| `MSP_RET_OK` | Success |
| `MSP_RET_BUSY` | Ring buffer empty; no frame available this tick |
| `MSP_RET_ERROR` | USB error or device disconnected |
| `MSP_RET_INVALID_PARAM` | Null handle or null pixel buffer |

### 4.4 Error reporting

`mlxusb_last_error()` stores its value in `thread_local` storage (errno model). Safe to call from any thread without data races. `mlxusb_strerror()` returns a pointer to a static string literal; never heap-allocated, safe to marshal in C# without a free.

---

## 5. Threading Model

### 5.1 Overlapped I/O with N=3 outstanding transfers

A synchronous `WinUsb_ReadPipe` loop leaves a software-induced gap between transfers — during which the device is sending but the host is not listening. At MLX90640's max rate (128 subpages/sec), this gap is long enough to cause NAKs and dropped subpages.

Instead, N=3 transfer slots are kept in-flight simultaneously. The pipe is never idle:

```
Slot 0: [read 780B]─────────────[re-queue]──────────────...
Slot 1:    [read 780B]─────────────[re-queue]────────────...
Slot 2:       [read 780B]─────────────[re-queue]─────────...
                               ↑
                        WaitForMultipleObjects fires,
                        process + re-queue before returning to wait
```

N=3 (rather than 2) provides a safety margin for OS scheduling jitter: if the reader thread is preempted for one slot's worth of time, two transfers are still in flight.

Note: WinUSB `RAW_IO` pipe policy is not used. `RAW_IO` requires buffer sizes to be a multiple of MPS (512 bytes for USB HS); 780 bytes is not. Standard overlapped I/O with multiple outstanding requests provides equivalent pipelining without that constraint.

### 5.2 Reader thread lifecycle

```
C# thread                        Reader thread
─────────────────────────────────────────────────────────
mlxusb_start()
  for i in 0..2:
    WinUsb_ReadPipe(0x81, buf[i], 780,
                    &transferred[i], &overlapped[i])
  CreateThread() ──────────────► loop:
                                   idx = WaitForMultipleObjects(
                                     4, [ev[0], ev[1], ev[2], stop_ev],
                                     FALSE, INFINITE)
                                   if idx == 3 (stop_ev): break
                                   GetOverlappedResult(overlapped[idx])
                                   validate → assemble → push
                                   WinUsb_ReadPipe(0x81, buf[idx], 780,
                                     &transferred[idx], &overlapped[idx])

  [render tick]
  mlxusb_dequeue_frame() ◄─────── CRITICAL_SECTION on ring buffer

mlxusb_stop()
  SetEvent(stop_ev) ───────────► exits loop, cancels pending I/O
  WaitForSingleObject(thread_) ◄─ thread exits
  returns
```

On stop, `CancelIoEx` is called on the device handle before `SetEvent` to unblock any pending `WinUsb_ReadPipe` calls cleanly.

### 5.3 Assembler state

The assembler is private to the reader thread — no locking required.

```
subpage_buf[2]      two 780-byte staging buffers
subpage_valid[2]    bool flags
last_seq            uint16_t, last accepted subpage sequence number
first_packet_seen   bool, initially false

Per received subpage:
  1. Validate magic, CRC
  2. If !first_packet_seen: set last_seq = seq, first_packet_seen = true
     Else if seq != (last_seq + 1) & 0xFFFF: gap detected —
       clear both valid flags, begin fresh with this subpage
  3. last_seq = seq
  4. Store into subpage_buf[subpage_id]
  5. Set subpage_valid[subpage_id] = true
  6. If both valid: merge checkerboard → mlxusb_frame_t, push to ring buffer,
     clear both valid flags
```

> The `first_packet_seen` flag handles the startup case: the device may have been streaming before the host connected, so the first received sequence number is accepted unconditionally. Subsequent gaps (device reset, USB stall recovery) are detected by the `(last_seq + 1) & 0xFFFF` comparison, which handles the uint16_t rollover at 65535 correctly.

### 5.4 Ring buffer concurrency

- **Writer:** reader thread (push)
- **Reader:** C# render thread (pop via `mlxusb_dequeue_frame`)
- **Protection:** `CRITICAL_SECTION` — user-space, avoids kernel transitions on the uncontended fast path
- **Full policy:** drop oldest frame, push new — latest thermal data always wins

---

## 6. Error Handling

| Scenario | Detection | Response |
|----------|-----------|----------|
| Device not found | `SetupDiGetClassDevs` returns no match | `mlxusb_open` returns `null`; `mlxusb_last_error` returns `MSP_RET_ERROR` |
| USB read failure | `WinUsb_ReadPipe` returns `FALSE` | Set internal error flag, exit reader loop; `mlxusb_dequeue_frame` returns `MSP_RET_ERROR` |
| CRC mismatch | Computed CRC ≠ trailer | Discard packet, clear assembler state, continue |
| Bad magic | Bytes `[0–1]` ≠ `0xDE 0xAD` | Discard full 780-byte packet, continue (bulk transfers are atomic — bad magic means bad packet, not stream misalignment) |
| Sequence gap | `seq != last_seq + 1` | Clear assembler state, begin fresh with new subpage |
| Ring buffer full | Head index catches tail | Drop oldest frame, push new frame |
| Dequeue after USB error | Internal error flag set | Return `MSP_RET_ERROR` immediately |
| Dequeue on empty buffer | Head == tail | Return `MSP_RET_BUSY` |
