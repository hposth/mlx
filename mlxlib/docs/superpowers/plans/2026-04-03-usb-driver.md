# mlxusb Driver Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Implement `mlxusb` — a host-side WinUSB driver inside `mlxlib.dll` that streams thermal frames from an ESP32-S3 MLX90640 and exposes a P/Invoke-safe C API for C# consumption.

**Architecture:** A background reader thread keeps N=3 overlapped bulk IN transfers in-flight on endpoint `0x81`, feeding completed 780-byte subpages to a frame assembler that merges checkerboard pairs into complete 32×24 frames. Finished frames sit in a 4-slot ring buffer until the C# render loop calls `mlxusb_dequeue_frame()`.

**Tech Stack:** C++17, WinUSB (winusb.lib), SetupAPI (setupapi.lib), Win32 threads, Google Test (via vcpkg)

**Spec:** `docs/superpowers/specs/2026-04-03-usb-driver-design.md`

---

## File Map

| File | Role |
|------|------|
| `mlxusb.h` | Public header: wire/frame structs, `extern "C"` API |
| `mlxusb_impl.h` | Internal header: `MlxRingBuffer`, `FrameAssembler`, pure helpers — included by both `mlxusb.cpp` and tests |
| `mlxusb.cpp` | WinUSB device open/close, overlapped reader thread, C API bodies |
| `tests/mlxusb_tests.cpp` | Google Test unit tests for all pure logic |
| `mlxlib.vcxproj` | Add new files + linker deps (`winusb.lib`, `setupapi.lib`) |

---

## Task 1: Test infrastructure + public header skeleton

**Files:**
- Create: `mlxusb.h`
- Create: `tests/mlxusb_tests.cpp`

- [ ] **Step 1: Install Google Test via vcpkg**

In a VS Developer Command Prompt:
```
vcpkg install gtest:x64-windows
vcpkg integrate install
```

Expected output: `All MSBuild C++ projects can now #include gtest/gtest.h`

- [ ] **Step 2: Create the tests directory**

```
mkdir tests
```

- [ ] **Step 3: Create `mlxusb.h`**

```cpp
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
```

- [ ] **Step 4: Create `tests/mlxusb_tests.cpp` skeleton**

```cpp
#include <gtest/gtest.h>
#include <windows.h>
#include "../mlxusb.h"
#include "../mlxusb_impl.h"

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
```

- [ ] **Step 5: Verify the header compiles**

In VS, add `mlxusb.h` to the project (File → Add → Existing Item), then Build. Expected: 0 errors, 0 warnings.

- [ ] **Step 6: Commit**

```bash
git add mlxusb.h tests/mlxusb_tests.cpp
git commit -m "feat: add mlxusb public header skeleton and test file"
```

---

## Task 2: CRC-16/CCITT

**Files:**
- Create: `mlxusb_impl.h` (start)
- Modify: `tests/mlxusb_tests.cpp`

- [ ] **Step 1: Write the failing test**

Add to `tests/mlxusb_tests.cpp` before `main()`:

```cpp
TEST(CrcTest, KnownVector) {
    // CRC-16/CCITT of ASCII "123456789" = 0x29B1 (standard test vector)
    const uint8_t data[] = "123456789";
    EXPECT_EQ(mlxusb_crc16(data, 9), 0x29B1u);
}

TEST(CrcTest, EmptyInput) {
    EXPECT_EQ(mlxusb_crc16(nullptr, 0), 0xFFFFu);
}

TEST(CrcTest, WireFrameCoverage) {
    // CRC covers bytes [2..777] of the wire frame (776 bytes)
    uint8_t buf[780] = {};
    buf[0] = MLXUSB_MAGIC_0;
    buf[1] = MLXUSB_MAGIC_1;
    buf[2] = MLXUSB_VERSION;
    uint16_t crc = mlxusb_crc16(buf + 2, 776);
    EXPECT_NE(crc, 0u);  // non-trivial over non-zero version byte
}
```

- [ ] **Step 2: Run test to verify it fails**

Build and run `tests/mlxusb_tests.exe`.
Expected: build error — `mlxusb_crc16` and `mlxusb_impl.h` not found.

- [ ] **Step 3: Create `mlxusb_impl.h` with CRC implementation**

```cpp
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
```

- [ ] **Step 4: Run test to verify it passes**

Expected output:
```
[==========] 3 tests from 1 test suite ran.
[  PASSED  ] 3 tests.
```

- [ ] **Step 5: Commit**

```bash
git add mlxusb_impl.h tests/mlxusb_tests.cpp
git commit -m "feat: add CRC-16/CCITT with tests"
```

---

## Task 3: float16 → float32 conversion

**Files:**
- Modify: `mlxusb_impl.h`
- Modify: `tests/mlxusb_tests.cpp`

- [ ] **Step 1: Write the failing tests**

Add to `tests/mlxusb_tests.cpp`:

```cpp
TEST(Fp16Test, Zero) {
    EXPECT_FLOAT_EQ(mlxusb_fp16_to_float(0x0000), 0.0f);
}

TEST(Fp16Test, One) {
    // fp16 1.0 = 0 01111 0000000000 = 0x3C00
    EXPECT_FLOAT_EQ(mlxusb_fp16_to_float(0x3C00), 1.0f);
}

TEST(Fp16Test, NegativeOne) {
    // fp16 -1.0 = 1 01111 0000000000 = 0xBC00
    EXPECT_FLOAT_EQ(mlxusb_fp16_to_float(0xBC00), -1.0f);
}

TEST(Fp16Test, Three) {
    // fp16 3.0 = 0 10000 1000000000 = 0x4200
    EXPECT_FLOAT_EQ(mlxusb_fp16_to_float(0x4200), 3.0f);
}

TEST(Fp16Test, TypicalAmbient) {
    // fp16 25.0 = 0 10011 1001000000 = 0x4E40
    EXPECT_NEAR(mlxusb_fp16_to_float(0x4E40), 25.0f, 0.01f);
}
```

- [ ] **Step 2: Run to verify failure**

Expected: build error — `mlxusb_fp16_to_float` not found.

- [ ] **Step 3: Add `mlxusb_fp16_to_float` to `mlxusb_impl.h`**

Add after `mlxusb_crc16`:

```cpp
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
```

- [ ] **Step 4: Run to verify all tests pass**

Expected:
```
[  PASSED  ] 8 tests.
```

- [ ] **Step 5: Commit**

```bash
git add mlxusb_impl.h tests/mlxusb_tests.cpp
git commit -m "feat: add float16 to float32 conversion with tests"
```

---

## Task 4: Checkerboard LUT

**Files:**
- Modify: `mlxusb_impl.h`
- Modify: `tests/mlxusb_tests.cpp`

- [ ] **Step 1: Write the failing tests**

Add to `tests/mlxusb_tests.cpp`:

```cpp
class LutTest : public ::testing::Test {
protected:
    uint16_t lut[2][384];
    void SetUp() override { mlxusb_compute_lut(lut); }
};

TEST_F(LutTest, AllPositionsCovered) {
    bool seen[768] = {};
    for (int sp = 0; sp < 2; sp++)
        for (int i = 0; i < 384; i++) {
            ASSERT_LT(lut[sp][i], 768u) << "Out of range at sp=" << sp << " i=" << i;
            ASSERT_FALSE(seen[lut[sp][i]]) << "Duplicate position " << lut[sp][i];
            seen[lut[sp][i]] = true;
        }
    for (int p = 0; p < 768; p++)
        EXPECT_TRUE(seen[p]) << "Position " << p << " not covered";
}

TEST_F(LutTest, CheckerboardAssignment) {
    // Pixel at (row, col) -> frame index row*32+col
    // Belongs to subpage (row+col)%2
    for (int row = 0; row < 24; row++) {
        for (int col = 0; col < 32; col++) {
            int expected_sp = (row + col) % 2;
            int frame_idx   = row * 32 + col;
            bool found = false;
            for (int i = 0; i < 384; i++) {
                if (lut[expected_sp][i] == frame_idx) { found = true; break; }
            }
            EXPECT_TRUE(found)
                << "Pixel (" << row << "," << col << ") not in subpage " << expected_sp;
        }
    }
}
```

- [ ] **Step 2: Run to verify failure**

Expected: build error — `mlxusb_compute_lut` not found.

- [ ] **Step 3: Add `mlxusb_compute_lut` to `mlxusb_impl.h`**

Add after `mlxusb_fp16_to_float`:

```cpp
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
```

- [ ] **Step 4: Run to verify all tests pass**

Expected:
```
[  PASSED  ] 10 tests.
```

- [ ] **Step 5: Commit**

```bash
git add mlxusb_impl.h tests/mlxusb_tests.cpp
git commit -m "feat: add checkerboard LUT with tests"
```

---

## Task 5: Ring buffer

**Files:**
- Modify: `mlxusb_impl.h`
- Modify: `tests/mlxusb_tests.cpp`

- [ ] **Step 1: Write the failing tests**

Add to `tests/mlxusb_tests.cpp`:

```cpp
class RingBufferTest : public ::testing::Test {
protected:
    MlxRingBuffer rb;
    void SetUp()    override { rb.init(); }
    void TearDown() override { rb.destroy(); }

    mlxusb_frame_t make_frame(uint16_t seq) {
        mlxusb_frame_t f = {};
        f.seq = seq;
        f.ta  = static_cast<float>(seq);
        for (int i = 0; i < 768; i++) f.pixels[i] = seq;
        return f;
    }
};

TEST_F(RingBufferTest, EmptyPopReturnsFalse) {
    mlxusb_frame_t out = {};
    EXPECT_FALSE(rb.pop(out));
}

TEST_F(RingBufferTest, PushPopRoundtrip) {
    rb.push(make_frame(7));
    mlxusb_frame_t out = {};
    ASSERT_TRUE(rb.pop(out));
    EXPECT_EQ(out.seq, 7u);
    EXPECT_FLOAT_EQ(out.ta, 7.0f);
}

TEST_F(RingBufferTest, FifoOrder) {
    rb.push(make_frame(1));
    rb.push(make_frame(2));
    rb.push(make_frame(3));
    mlxusb_frame_t out = {};
    ASSERT_TRUE(rb.pop(out)); EXPECT_EQ(out.seq, 1u);
    ASSERT_TRUE(rb.pop(out)); EXPECT_EQ(out.seq, 2u);
    ASSERT_TRUE(rb.pop(out)); EXPECT_EQ(out.seq, 3u);
    EXPECT_FALSE(rb.pop(out));
}

TEST_F(RingBufferTest, OverflowDropsOldest) {
    // Push 5 frames into a 4-slot buffer; frame 1 (oldest) is dropped
    for (uint16_t i = 1; i <= 5; i++) rb.push(make_frame(i));
    mlxusb_frame_t out = {};
    ASSERT_TRUE(rb.pop(out)); EXPECT_EQ(out.seq, 2u);  // 1 was dropped
    ASSERT_TRUE(rb.pop(out)); EXPECT_EQ(out.seq, 3u);
    ASSERT_TRUE(rb.pop(out)); EXPECT_EQ(out.seq, 4u);
    ASSERT_TRUE(rb.pop(out)); EXPECT_EQ(out.seq, 5u);
    EXPECT_FALSE(rb.pop(out));
}
```

- [ ] **Step 2: Run to verify failure**

Expected: build error — `MlxRingBuffer` not found.

- [ ] **Step 3: Add `MlxRingBuffer` to `mlxusb_impl.h`**

Add after `mlxusb_compute_lut`:

```cpp
struct MlxRingBuffer {
    static constexpr int SLOTS = 4;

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
```

- [ ] **Step 4: Run to verify all tests pass**

Expected:
```
[  PASSED  ] 14 tests.
```

- [ ] **Step 5: Commit**

```bash
git add mlxusb_impl.h tests/mlxusb_tests.cpp
git commit -m "feat: add ring buffer with CRITICAL_SECTION and tests"
```

---

## Task 6: Frame assembler

**Files:**
- Modify: `mlxusb_impl.h`
- Modify: `tests/mlxusb_tests.cpp`

- [ ] **Step 1: Write the failing tests**

Add to `tests/mlxusb_tests.cpp`:

```cpp
// Builds a valid wire_t with correct CRC and distinct pixel values.
static void make_wire(mlxusb_wire_t* w, uint8_t subpage_id, uint16_t seq) {
    memset(w, 0, sizeof(*w));
    w->magic[0]   = MLXUSB_MAGIC_0;
    w->magic[1]   = MLXUSB_MAGIC_1;
    w->version    = MLXUSB_VERSION;
    w->subpage_id = subpage_id;
    w->seq        = seq;
    w->length     = MLXUSB_PAYLOAD_LEN;
    w->ta_fp16    = 0x3C00;  // 1.0
    for (int i = 0; i < 384; i++)
        w->pixels[i] = static_cast<uint16_t>(subpage_id * 1000 + i);
    const uint8_t* raw = reinterpret_cast<const uint8_t*>(w);
    w->crc = mlxusb_crc16(raw + 2, 776);  // bytes [2..777]
}

class AssemblerTest : public ::testing::Test {
protected:
    FrameAssembler asm_;
    MlxRingBuffer  rb_;
    void SetUp()    override { asm_.init(); rb_.init(); }
    void TearDown() override { rb_.destroy(); }
};

TEST_F(AssemblerTest, BadMagicRejected) {
    mlxusb_wire_t w;
    make_wire(&w, 0, 0);
    w.magic[0] = 0xFF;  // corrupt
    asm_.process(reinterpret_cast<uint8_t*>(&w), rb_);
    mlxusb_frame_t out = {};
    EXPECT_FALSE(rb_.pop(out));
}

TEST_F(AssemblerTest, BadCrcRejected) {
    mlxusb_wire_t w;
    make_wire(&w, 0, 0);
    w.crc ^= 0x0001;  // flip one bit
    asm_.process(reinterpret_cast<uint8_t*>(&w), rb_);
    mlxusb_frame_t out = {};
    EXPECT_FALSE(rb_.pop(out));
}

TEST_F(AssemblerTest, SingleSubpageNoFrame) {
    mlxusb_wire_t w;
    make_wire(&w, 0, 0);
    asm_.process(reinterpret_cast<uint8_t*>(&w), rb_);
    mlxusb_frame_t out = {};
    EXPECT_FALSE(rb_.pop(out));  // need both subpages
}

TEST_F(AssemblerTest, TwoSubpagesProduceFrame) {
    mlxusb_wire_t w0, w1;
    make_wire(&w0, 0, 0);
    make_wire(&w1, 1, 1);
    asm_.process(reinterpret_cast<uint8_t*>(&w0), rb_);
    asm_.process(reinterpret_cast<uint8_t*>(&w1), rb_);
    mlxusb_frame_t out = {};
    ASSERT_TRUE(rb_.pop(out));
    EXPECT_EQ(out.seq, 1u);                 // completing subpage seq
    EXPECT_NEAR(out.ta, 1.0f, 0.01f);      // fp16 0x3C00 = 1.0
}

TEST_F(AssemblerTest, PixelsCorrectlyInterleaved) {
    mlxusb_wire_t w0, w1;
    make_wire(&w0, 0, 0);
    make_wire(&w1, 1, 1);
    asm_.process(reinterpret_cast<uint8_t*>(&w0), rb_);
    asm_.process(reinterpret_cast<uint8_t*>(&w1), rb_);
    mlxusb_frame_t out = {};
    ASSERT_TRUE(rb_.pop(out));
    // Pixel (0,0): row+col=0 even -> subpage 0, first pixel in sp0 -> value 0*1000+0=0
    EXPECT_EQ(out.pixels[0], 0u);
    // Pixel (0,1): row+col=1 odd -> subpage 1, first pixel in sp1 -> value 1*1000+0=1000
    EXPECT_EQ(out.pixels[1], 1000u);
    // Pixel (0,2): row+col=2 even -> subpage 0, second pixel in sp0 -> value 0*1000+1=1
    EXPECT_EQ(out.pixels[2], 1u);
}

TEST_F(AssemblerTest, SequenceGapResetState) {
    mlxusb_wire_t w0, w1, w2;
    make_wire(&w0, 0, 0);
    make_wire(&w1, 0, 5);  // gap: seq jumps from 0 to 5 -> reset
    make_wire(&w2, 1, 6);

    asm_.process(reinterpret_cast<uint8_t*>(&w0), rb_);  // sp0 seq=0 stored
    asm_.process(reinterpret_cast<uint8_t*>(&w1), rb_);  // gap! state reset, sp0 seq=5 stored
    asm_.process(reinterpret_cast<uint8_t*>(&w2), rb_);  // sp1 seq=6, frame complete

    mlxusb_frame_t out = {};
    ASSERT_TRUE(rb_.pop(out));
    EXPECT_EQ(out.seq, 6u);  // frame built from w1+w2, not w0+w2
}
```

- [ ] **Step 2: Run to verify failure**

Expected: build error — `FrameAssembler` not found.

- [ ] **Step 3: Add `FrameAssembler` to `mlxusb_impl.h`**

Add after `MlxRingBuffer`:

```cpp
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
```

- [ ] **Step 4: Run to verify all tests pass**

Expected:
```
[  PASSED  ] 20 tests.
```

- [ ] **Step 5: Commit**

```bash
git add mlxusb_impl.h tests/mlxusb_tests.cpp
git commit -m "feat: add frame assembler with checkerboard merge and tests"
```

---

## Task 7: WinUSB device open/close + C API lifecycle

**Files:**
- Create: `mlxusb.cpp`
- Modify: `mlxusb.h` (no changes — declarations already present)

This task requires the physical device for integration testing. Unit tests are not practical for SetupAPI enumeration.

- [ ] **Step 1: Create `mlxusb.cpp`**

```cpp
#include "pch.h"
#include "mlxusb.h"
#include "mlxusb_impl.h"
#include <winusb.h>
#include <setupapi.h>
#include <devguid.h>
#include <cfgmgr32.h>
#include <string>

#pragma comment(lib, "winusb.lib")
#pragma comment(lib, "setupapi.lib")

static constexpr uint16_t TARGET_VID = 0x303A;
static constexpr uint16_t TARGET_PID = 0x4001;
static constexpr uint8_t  BULK_IN_EP = 0x81;
static constexpr int      N_TRANSFERS = 3;

static thread_local mspRet tl_last_error = MSP_RET_OK;

// ─── Internal driver class ──────────────────────────────────────────────────

struct MlxUsbDriver {
    HANDLE           device_   = INVALID_HANDLE_VALUE;
    WINUSB_INTERFACE_HANDLE winusb_ = nullptr;
    MlxRingBuffer    ring_;
    FrameAssembler   assembler_;

    struct Slot {
        uint8_t    buf[MLXUSB_WIRE_SIZE];
        OVERLAPPED ov  = {};
        ULONG      transferred = 0;
    } slots_[N_TRANSFERS];

    HANDLE stop_event_ = nullptr;
    HANDLE thread_     = nullptr;
    HANDLE io_events_[N_TRANSFERS] = {};
    bool   error_      = false;

    bool open();
    void close();

private:
    static DWORD WINAPI reader_thread(LPVOID param);
    void run();
};

// ─── Device enumeration ─────────────────────────────────────────────────────

bool MlxUsbDriver::open() {
    // Build the device instance ID substring to match VID/PID
    char match[32];
    snprintf(match, sizeof(match), "vid_%04x&pid_%04x", TARGET_VID, TARGET_PID);

    HDEVINFO dev_info = SetupDiGetClassDevs(
        nullptr, "USB", nullptr, DIGCF_PRESENT | DIGCF_ALLCLASSES);
    if (dev_info == INVALID_HANDLE_VALUE) {
        tl_last_error = MSP_RET_ERROR;
        return false;
    }

    SP_DEVICE_INTERFACE_DATA iface_data = {};
    iface_data.cbSize = sizeof(iface_data);

    // Use the WinUSB device interface GUID
    GUID winusb_guid = {0xDEE824EF,0x729B,0x4A0E,
                        {0x9C,0x14,0xB7,0x11,0x7D,0x33,0xA8,0x17}};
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
        auto detail = reinterpret_cast<SP_DEVICE_INTERFACE_DETAIL_DATA*>(
            new uint8_t[needed]);
        detail->cbSize = sizeof(SP_DEVICE_INTERFACE_DETAIL_DATA);
        if (!SetupDiGetDeviceInterfaceDetail(di, &id, detail, needed,
                                              nullptr, nullptr)) {
            delete[] reinterpret_cast<uint8_t*>(detail);
            continue;
        }

        // Match VID/PID in the device path string (case-insensitive)
        std::string path(detail->DevicePath);
        delete[] reinterpret_cast<uint8_t*>(detail);

        std::string lower = path;
        for (auto& c : lower) c = static_cast<char>(tolower(c));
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
```

- [ ] **Step 2: Add `mlxusb_open` / `mlxusb_close` to `mlxusb.cpp`**

Append to `mlxusb.cpp`:

```cpp
// ─── C API ──────────────────────────────────────────────────────────────────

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
```

- [ ] **Step 3: Add `mlxusb.cpp` to the VS project**

In VS Solution Explorer: right-click the project → Add → Existing Item → select `mlxusb.cpp`.

- [ ] **Step 4: Build the project**

Build → Build Solution.
Expected: 0 errors.

- [ ] **Step 5: Manual integration test — device open**

Plug in the ESP32-S3. In a small throwaway `main()` or the VS debugger immediate window:
```cpp
void* h = mlxusb_open();
assert(h != nullptr);  // device found
mlxusb_close(h);
```
Expected: no assertion, no crash.

- [ ] **Step 6: Commit**

```bash
git add mlxusb.cpp
git commit -m "feat: add WinUSB device enumeration and open/close"
```

---

## Task 8: Overlapped reader thread

**Files:**
- Modify: `mlxusb.cpp`

- [ ] **Step 1: Add the reader thread and `mlxusb_start`/`mlxusb_stop`**

Append to `mlxusb.cpp` (before the closing `extern "C"` brace, add `start`/`stop`; add the thread method):

```cpp
// Inside MlxUsbDriver:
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
        // ERROR_IO_PENDING is expected
    }

    HANDLE wait_handles[N_TRANSFERS + 1];
    for (int i = 0; i < N_TRANSFERS; i++) wait_handles[i] = io_events_[i];
    wait_handles[N_TRANSFERS] = stop_event_;

    while (true) {
        DWORD w = WaitForMultipleObjects(
            N_TRANSFERS + 1, wait_handles, FALSE, INFINITE);

        if (w == WAIT_OBJECT_0 + N_TRANSFERS)
            break;  // stop event

        if (w < WAIT_OBJECT_0 || w >= WAIT_OBJECT_0 + N_TRANSFERS) {
            error_ = true;
            break;
        }

        int i = static_cast<int>(w - WAIT_OBJECT_0);
        ULONG transferred = 0;
        BOOL ok = GetOverlappedResult(device_, &slots_[i].ov,
                                      &transferred, FALSE);
        if (!ok || transferred != MLXUSB_WIRE_SIZE) {
            error_ = true;
            break;
        }

        assembler_.process(slots_[i].buf, ring_);

        // Re-queue this slot immediately
        ResetEvent(io_events_[i]);
        memset(&slots_[i].ov, 0, sizeof(OVERLAPPED));
        slots_[i].ov.hEvent = io_events_[i];
        WinUsb_ReadPipe(winusb_, BULK_IN_EP,
                        slots_[i].buf, MLXUSB_WIRE_SIZE,
                        &slots_[i].transferred, &slots_[i].ov);
    }
}
```

Add `mlxusb_start` and `mlxusb_stop` inside `extern "C"`:

```cpp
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

    CancelIoEx(drv->device_, nullptr);  // unblock pending reads
    SetEvent(drv->stop_event_);
    WaitForSingleObject(drv->thread_, INFINITE);

    CloseHandle(drv->thread_); drv->thread_ = nullptr;
    CloseHandle(drv->stop_event_); drv->stop_event_ = nullptr;
    for (int i = 0; i < N_TRANSFERS; i++) {
        CloseHandle(drv->io_events_[i]);
        drv->io_events_[i] = nullptr;
    }
    return MSP_RET_OK;
}
```

- [ ] **Step 2: Build the project**

Build → Build Solution.
Expected: 0 errors.

- [ ] **Step 3: Manual integration test — frame streaming**

```cpp
void* h = mlxusb_open();
assert(h != nullptr);
assert(mlxusb_start(h) == MSP_RET_OK);

Sleep(500);  // let frames accumulate

uint16_t pixels[768] = {};
float ta = 0.f;
uint16_t seq = 0;
mspRet r = mlxusb_dequeue_frame(h, pixels, &ta, &seq);
assert(r == MSP_RET_OK);
printf("Frame seq=%u, Ta=%.1fC, pixel[0]=%u\n", seq, ta, pixels[0]);

mlxusb_stop(h);
mlxusb_close(h);
```

Expected: frame received, Ta in a reasonable range (~15–35°C), pixel values non-zero.

- [ ] **Step 4: Commit**

```bash
git add mlxusb.cpp
git commit -m "feat: add overlapped reader thread with N=3 in-flight transfers"
```

---

## Task 9: Dequeue + error API (automated tests)

**Files:**
- Modify: `mlxusb.cpp`
- Modify: `tests/mlxusb_tests.cpp`

- [ ] **Step 1: Add `mlxusb_dequeue_frame` to `mlxusb.cpp` inside `extern "C"`**

```cpp
MLXLIB_API mspRet mlxusb_dequeue_frame(void*     handle,
                                        uint16_t* pixels,
                                        float*    ta,
                                        uint16_t* seq) {
    if (!handle || !pixels || !ta || !seq)
        return MSP_RET_INVALID_PARAM;
    auto* drv = static_cast<MlxUsbDriver*>(handle);
    if (drv->error_)
        return MSP_RET_ERROR;
    mlxusb_frame_t frame;
    if (!drv->ring_.pop(frame))
        return MSP_RET_BUSY;
    memcpy(pixels, frame.pixels, sizeof(frame.pixels));
    *ta  = frame.ta;
    *seq = frame.seq;
    return MSP_RET_OK;
}
```

- [ ] **Step 2: Write dequeue tests (no hardware needed — tests ring buffer + error states)**

Add to `tests/mlxusb_tests.cpp`:

```cpp
TEST(StrerrorTest, AllCodesReturnNonNull) {
    for (int code = 0; code <= 7; code++) {
        const char* s = mlxusb_strerror(static_cast<mspRet>(code));
        EXPECT_NE(s, nullptr) << "code=" << code;
        EXPECT_GT(strlen(s), 0u) << "code=" << code;
    }
}

TEST(StrerrorTest, UnknownCodeReturnsFallback) {
    const char* s = mlxusb_strerror(static_cast<mspRet>(99));
    EXPECT_NE(s, nullptr);
}
```

- [ ] **Step 3: Run tests**

Expected:
```
[  PASSED  ] 22 tests.
```

- [ ] **Step 4: Build the full DLL**

Build → Build Solution.
Expected: 0 errors.

- [ ] **Step 5: Commit**

```bash
git add mlxusb.cpp tests/mlxusb_tests.cpp
git commit -m "feat: add mlxusb_dequeue_frame and complete C API"
```

---

## Task 10: Project integration

**Files:**
- Modify: `mlxlib.vcxproj`

- [ ] **Step 1: Verify new files are in the project**

In VS Solution Explorer, confirm the following are listed under the project:
- `mlxusb.h`
- `mlxusb_impl.h`
- `mlxusb.cpp`

If any are missing: right-click project → Add → Existing Item.

- [ ] **Step 2: Confirm linker dependencies**

The `#pragma comment(lib, ...)` lines in `mlxusb.cpp` handle `winusb.lib` and `setupapi.lib` automatically. Verify by building and checking that no `LNK2019` errors appear for `WinUsb_*` or `SetupDi*` symbols.

- [ ] **Step 3: Set C++ language standard to C++17**

Project Properties → C/C++ → Language → C++ Language Standard → ISO C++17 (`/std:c++17`).

Required for `static_assert` with no message (C++17 feature used in `mlxusb.h`).

- [ ] **Step 4: Final clean build**

Build → Clean Solution, then Build → Build Solution.
Expected: 0 errors, 0 warnings (or only expected warnings from existing code).

- [ ] **Step 5: Run all tests one final time**

```
tests\mlxusb_tests.exe
```

Expected:
```
[==========] 22 tests from N test suites ran.
[  PASSED  ] 22 tests.
```

- [ ] **Step 6: Commit**

```bash
git add mlxlib.vcxproj
git commit -m "feat: integrate mlxusb into VS project, set C++17"
```

---

## Manual Integration Checklist

After all tasks complete, verify end-to-end with the physical device:

- [ ] Device enumerates in Device Manager as "WINUSB2 VSC" under Universal Serial Bus devices
- [ ] `mlxusb_open()` returns non-null handle
- [ ] `mlxusb_start()` returns `MSP_RET_OK`
- [ ] After 500ms, `mlxusb_dequeue_frame()` returns `MSP_RET_OK` with non-zero pixel data
- [ ] `Ta` is in a physically plausible range (15–35°C for room temperature)
- [ ] `seq` increments by 1 between consecutive calls (no dropped frames at rest)
- [ ] `mlxusb_stop()` returns cleanly within 1 second
- [ ] `mlxusb_close()` does not crash or leak handles (verify with Process Explorer → Handles)
