#include <gtest/gtest.h>
#include <windows.h>
#include "../mlxusb.h"
#include "../mlxusb_impl.h"

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
