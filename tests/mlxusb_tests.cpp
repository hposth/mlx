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

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
