#include <gtest/gtest.h>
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

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
