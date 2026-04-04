#include <gtest/gtest.h>
#include <cmath>
#include <cstring>
#include <windows.h>
#include "../mlxusb.h"
#include "../mlxusb_impl.h"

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
    EXPECT_EQ(crc, 0x7BE9u);  // CRC of 776 bytes: version=0x01, all other bytes zero
}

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

TEST(Fp16Test, Subnormal) {
    // Smallest positive subnormal fp16: 0x0001 = 2^-24 ≈ 5.96e-8
    EXPECT_NEAR(mlxusb_fp16_to_float(0x0001), 5.96046448e-8f, 1e-14f);
}

TEST(Fp16Test, PositiveInfinity) {
    // fp16 +Inf = 0 11111 0000000000 = 0x7C00
    float result = mlxusb_fp16_to_float(0x7C00);
    EXPECT_TRUE(std::isinf(result) && result > 0.0f);
}

TEST(Fp16Test, NaN) {
    // fp16 NaN = 0 11111 0000000001 = 0x7C01
    float result = mlxusb_fp16_to_float(0x7C01);
    EXPECT_TRUE(std::isnan(result));
}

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

TEST_F(RingBufferTest, PushToCapacity) {
    // Push exactly 4 frames (full capacity); all should survive without dropping
    for (uint16_t i = 1; i <= 4; i++) rb.push(make_frame(i));
    mlxusb_frame_t out = {};
    ASSERT_TRUE(rb.pop(out)); EXPECT_EQ(out.seq, 1u);
    ASSERT_TRUE(rb.pop(out)); EXPECT_EQ(out.seq, 2u);
    ASSERT_TRUE(rb.pop(out)); EXPECT_EQ(out.seq, 3u);
    ASSERT_TRUE(rb.pop(out)); EXPECT_EQ(out.seq, 4u);
    EXPECT_FALSE(rb.pop(out));
}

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
    w->crc = mlxusb_crc16(raw + 2, 776);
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
    w.magic[0] = 0xFF;
    asm_.process(reinterpret_cast<uint8_t*>(&w), rb_);
    mlxusb_frame_t out = {};
    EXPECT_FALSE(rb_.pop(out));
}

TEST_F(AssemblerTest, BadCrcRejected) {
    mlxusb_wire_t w;
    make_wire(&w, 0, 0);
    w.crc ^= 0x0001;
    asm_.process(reinterpret_cast<uint8_t*>(&w), rb_);
    mlxusb_frame_t out = {};
    EXPECT_FALSE(rb_.pop(out));
}

TEST_F(AssemblerTest, SingleSubpageNoFrame) {
    mlxusb_wire_t w;
    make_wire(&w, 0, 0);
    asm_.process(reinterpret_cast<uint8_t*>(&w), rb_);
    mlxusb_frame_t out = {};
    EXPECT_FALSE(rb_.pop(out));
}

TEST_F(AssemblerTest, TwoSubpagesProduceFrame) {
    mlxusb_wire_t w0, w1;
    make_wire(&w0, 0, 0);
    make_wire(&w1, 1, 1);
    asm_.process(reinterpret_cast<uint8_t*>(&w0), rb_);
    asm_.process(reinterpret_cast<uint8_t*>(&w1), rb_);
    mlxusb_frame_t out = {};
    ASSERT_TRUE(rb_.pop(out));
    EXPECT_EQ(out.seq, 1u);
    EXPECT_NEAR(out.ta, 1.0f, 0.01f);
}

TEST_F(AssemblerTest, PixelsCorrectlyInterleaved) {
    mlxusb_wire_t w0, w1;
    make_wire(&w0, 0, 0);
    make_wire(&w1, 1, 1);
    asm_.process(reinterpret_cast<uint8_t*>(&w0), rb_);
    asm_.process(reinterpret_cast<uint8_t*>(&w1), rb_);
    mlxusb_frame_t out = {};
    ASSERT_TRUE(rb_.pop(out));
    EXPECT_EQ(out.pixels[0], 0u);      // (0,0) sp0 pixel 0: 0*1000+0=0
    EXPECT_EQ(out.pixels[1], 1000u);   // (0,1) sp1 pixel 0: 1*1000+0=1000
    EXPECT_EQ(out.pixels[2], 1u);      // (0,2) sp0 pixel 1: 0*1000+1=1
}

TEST_F(AssemblerTest, SequenceGapResetState) {
    mlxusb_wire_t w0, w1, w2;
    make_wire(&w0, 0, 0);
    make_wire(&w1, 0, 5);  // gap: seq jumps 0->5 -> reset
    make_wire(&w2, 1, 6);
    asm_.process(reinterpret_cast<uint8_t*>(&w0), rb_);  // sp0 seq=0 stored
    asm_.process(reinterpret_cast<uint8_t*>(&w1), rb_);  // gap, reset, sp0 seq=5 stored
    asm_.process(reinterpret_cast<uint8_t*>(&w2), rb_);  // sp1 seq=6, frame complete
    mlxusb_frame_t out = {};
    ASSERT_TRUE(rb_.pop(out));
    EXPECT_EQ(out.seq, 6u);  // built from w1+w2, not w0+w2
}

TEST(StrerrorTest, AllCodesReturnNonNull) {
    for (int code = 0; code <= 7; code++) {
        const char* s = mlxusb_strerror_impl(static_cast<mspRet>(code));
        EXPECT_NE(s, nullptr) << "code=" << code;
        EXPECT_GT(strlen(s), 0u) << "code=" << code;
    }
}

TEST(StrerrorTest, UnknownCodeReturnsFallback) {
    const char* s = mlxusb_strerror_impl(static_cast<mspRet>(99));
    EXPECT_NE(s, nullptr);
}

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
