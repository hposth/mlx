#pragma once
#include <cstdint>


typedef uint8_t mspRet;

enum eMspRet {
	MSP_RET_OK = 0,
	MSP_RET_ERROR = 1,
	MSP_RET_TIMEOUT = 2,
	MSP_RET_INVALID_PARAM = 3,
	MSP_RET_NOT_SUPPORTED = 4,
	MSP_RET_NO_MEMORY = 5,
	MSP_RET_BUSY = 6,
    MSP_RET_UNKNOWN_ERROR = 7
};
