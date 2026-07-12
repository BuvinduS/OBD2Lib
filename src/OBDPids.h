#pragma once
#include <cstdint>
#include <cstddef>

namespace obd {

// Mode 01 = current powertrain diagnostic data ("live data"), the only
// mode needed for the 5 core PIDs. VIN lives under Mode 09.
constexpr uint8_t MODE_CURRENT_DATA = 0x01;
constexpr uint8_t MODE_VEHICLE_INFO = 0x09;

constexpr uint8_t PID_ENGINE_LOAD  = 0x04;
constexpr uint8_t PID_COOLANT_TEMP = 0x05;
constexpr uint8_t PID_RPM          = 0x0C;
constexpr uint8_t PID_SPEED        = 0x0D;
constexpr uint8_t PID_THROTTLE     = 0x11;
constexpr uint8_t PID_VIN          = 0x02; // under Mode 09 -- multi-frame, see note below

// "PIDs supported" queries -- each returns a 4-byte bitmask covering the
// NEXT 32 PIDs (query 0x00 -> learn support for PIDs 0x01-0x20, query
// 0x20 -> learn support for 0x21-0x40, and so on). All 5 core PIDs fall
// within 0x01-0x20, so PID_SUPPORTED_01_20 alone covers this library's
// current scope -- the rest are declared for when the PID table grows
// past that range (see OBD2::querySupportedPIDs / isPidSupported).
constexpr uint8_t PID_SUPPORTED_01_20 = 0x00;
constexpr uint8_t PID_SUPPORTED_21_40 = 0x20;
constexpr uint8_t PID_SUPPORTED_41_60 = 0x40;
constexpr uint8_t PID_SUPPORTED_61_80 = 0x60;

// Decode functions take the raw A/B/... data bytes from a positive
// response (i.e. the bytes *after* the echoed mode+pid -- see
// OBD2::tryParseResponse for exactly where these come from) and return
// the physical value in the unit given in OBDPidInfo::unit. Formulas are
// the standard SAE J1979 ones, same ones ELMduino/python-obd use.
float decodeEngineLoad(const uint8_t* d);   // A * 100 / 255   -> %
float decodeCoolantTemp(const uint8_t* d);  // A - 40          -> degC
float decodeRPM(const uint8_t* d);          // ((A*256)+B)/4   -> rpm
float decodeSpeed(const uint8_t* d);        // A               -> km/h
float decodeThrottle(const uint8_t* d);     // A * 100 / 255   -> %

struct OBDPidInfo {
    uint8_t     pid;
    uint8_t     mode;
    uint8_t     responseBytes;  // number of A/B/.. data bytes expected (1 or 2 here)
    const char* name;           // matches the field name in mqtt-topics.md payloads
    const char* unit;
    float (*decode)(const uint8_t*);
};

// The 5 "core" PIDs used in normal-mode telemetry (see mqtt-topics.md).
// Field names below match the JSON keys the OBD publisher will need to
// emit, so the mapping from CAN response to MQTT payload is a straight
// lookup once this table exists.
//
// VIN (Mode 09 PID 02) is deliberately NOT in this table. It's a 17-byte
// ASCII response that doesn't fit in one CAN frame's 7 usable payload
// bytes, so it needs ISO-TP multi-frame reassembly (consecutive frames +
// flow control) before it can be read at all. That's the next step after
// single-frame parsing is solid -- see OBD2::requestVIN for where it'll
// plug in.
constexpr OBDPidInfo CORE_PIDS[] = {
    { PID_ENGINE_LOAD,  MODE_CURRENT_DATA, 1, "engine_load_pct", "%",    decodeEngineLoad  },
    { PID_COOLANT_TEMP, MODE_CURRENT_DATA, 1, "coolant_temp_c",  "degC", decodeCoolantTemp },
    { PID_RPM,          MODE_CURRENT_DATA, 2, "rpm",             "rpm",  decodeRPM         },
    { PID_SPEED,        MODE_CURRENT_DATA, 1, "speed_kmh",       "km/h", decodeSpeed       },
    { PID_THROTTLE,     MODE_CURRENT_DATA, 1, "throttle_pct",    "%",    decodeThrottle    },
};
constexpr size_t CORE_PID_COUNT = sizeof(CORE_PIDS) / sizeof(CORE_PIDS[0]);

// Linear scan over CORE_PIDS -- fine at 5 entries, revisit if the table
// grows to cover the full "advanced" all_pids set (see mqtt-topics.md /
// schema-reference.md notes on advanced mode being transient/unstored).
const OBDPidInfo* findPidInfo(uint8_t pid);

} // namespace obd