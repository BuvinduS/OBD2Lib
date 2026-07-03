#include "OBDPids.h"

namespace obd {

float decodeEngineLoad(const uint8_t* d) {
    return d[0] * 100.0f / 255.0f;
}

float decodeCoolantTemp(const uint8_t* d) {
    return static_cast<float>(d[0]) - 40.0f;
}

float decodeRPM(const uint8_t* d) {
    return ((d[0] * 256.0f) + d[1]) / 4.0f;
}

float decodeSpeed(const uint8_t* d) {
    return static_cast<float>(d[0]);
}

float decodeThrottle(const uint8_t* d) {
    return d[0] * 100.0f / 255.0f;
}

const OBDPidInfo* findPidInfo(uint8_t pid) {
    for (size_t i = 0; i < CORE_PID_COUNT; ++i) {
        if (CORE_PIDS[i].pid == pid) {
            return &CORE_PIDS[i];
        }
    }
    return nullptr;
}

} // namespace obd