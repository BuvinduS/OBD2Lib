#include "OBD2.h"
#include "IsoTpConstants.h"

#if defined(ARDUINO)
#include <Arduino.h>
#else
// Allows this file to compile in a host-side/unit-test build without the
// Arduino core -- provide millis() from wherever the test harness stubs
// it. Not wired up yet, just keeping the door open since testing the
// protocol layer without real hardware is the whole point of the
// transport abstraction.
extern uint32_t millis();
#endif

namespace obd {

bool OBD2::sendModePidRequest(uint32_t canId, uint8_t mode, uint8_t pid) {
    CANFrame frame;
    frame.id = canId;
    frame.dlc = 8;
    // ISO-TP single-frame PCI byte: high nibble 0x0 = single frame,
    // low nibble = number of following payload bytes. Payload here is
    // just [mode, pid] = 2 bytes -- true for every OBD-II *request*
    // (Mode 01 or Mode 09), even when the *response* ends up needing
    // multiple frames (as VIN's does).
    frame.data[0] = 0x02;
    frame.data[1] = mode;
    frame.data[2] = pid;
    frame.data[3] = 0x00;
    frame.data[4] = 0x00;
    frame.data[5] = 0x00;
    frame.data[6] = 0x00;
    frame.data[7] = 0x00;
    return transport_.sendFrame(frame);
}

bool OBD2::sendRequestFrame(const OBDPidInfo& info) {
    return sendModePidRequest(OBD_FUNCTIONAL_REQUEST_ID, info.mode, info.pid);
}

bool OBD2::tryParseResponse(const CANFrame& frame, const OBDPidInfo& info, float& outValue) {
    if (frame.id < OBD_RESPONSE_ID_MIN || frame.id > OBD_RESPONSE_ID_MAX) {
        return false; // not an ECU response frame at all
    }
    if (frame.dlc < 1) {
        return false;
    }

    const uint8_t pci = frame.data[0];
    const uint8_t frameType = (pci >> 4) & 0x0F;
    if (frameType != 0x0) {
        // Not a single frame (0x1/0x2/0x3 = first/consecutive/flow-control
        // frame of a multi-frame ISO-TP message). We don't handle those
        // yet -- see OBD2.h note on requestVIN. Ignore rather than error,
        // since a VIN response arriving while we're polling core PIDs is
        // a real scenario once both exist.
        return false;
    }

    const uint8_t payloadLen = pci & 0x0F;
    // Payload = [respMode, pid, A, B, ...]; need at least respMode+pid.
    if (payloadLen < 2 || payloadLen > 7) {
        return false;
    }

    const uint8_t respMode = frame.data[1];
    const uint8_t respPid  = frame.data[2];

    // 0x7F = negative response (mode byte echoes 0x7F, next byte is the
    // *requested* mode, then a NRC error code). Distinct from a mode
    // mismatch below -- worth distinguishing in logs later, but for now
    // both just mean "not our answer."
    if (respMode == 0x7F) {
        return false;
    }

    if (respMode != (info.mode | 0x40) || respPid != info.pid) {
        return false; // response to a different PID (or stray traffic)
    }

    const uint8_t dataLen = payloadLen - 2; // bytes after mode+pid echo
    if (dataLen < info.responseBytes) {
        return false; // truncated/malformed for this PID
    }

    outValue = info.decode(&frame.data[3]);
    return true;
}

bool OBD2::requestPID(uint8_t pid) {
    if (state_ != QueryState::IDLE) {
        return false; // one in flight already -- see header note on queuing
    }
    const OBDPidInfo* info = findPidInfo(pid);
    if (info == nullptr) {
        return false; // not a core PID we know how to decode
    }
    if (!sendRequestFrame(*info)) {
        return false; // transport TX failed/full
    }
    pendingInfo_ = info;
    requestSentAtMs_ = millis();
    timeoutMs_ = 1000;
    state_ = QueryState::WAITING;
    return true;
}

void OBD2::update() {
    if (state_ != QueryState::WAITING) {
        return;
    }

    CANFrame frame;
    while (transport_.receiveFrame(frame)) {
        float value;
        if (tryParseResponse(frame, *pendingInfo_, value)) {
            result_ = value;
            state_ = QueryState::READY;
            return;
        }
        // Not our frame (or not a single-frame response) -- keep
        // draining in case the real response is queued behind it.
    }

    if (millis() - requestSentAtMs_ > timeoutMs_) {
        state_ = QueryState::TIMED_OUT;
    }
}

bool OBD2::getResult(float& outValue) {
    if (state_ != QueryState::READY) {
        return false;
    }
    outValue = result_;
    pendingInfo_ = nullptr;
    state_ = QueryState::IDLE;
    return true;
}

bool OBD2::queryPID(uint8_t pid, float& outValue, uint32_t timeoutMs) {
    if (!requestPID(pid)) {
        return false;
    }
    timeoutMs_ = timeoutMs; // override the default set in requestPID()

    while (state_ == QueryState::WAITING) {
        update();
    }

    if (state_ == QueryState::READY) {
        return getResult(outValue);
    }

    // TIMED_OUT -- reset to IDLE so the next call isn't blocked.
    state_ = QueryState::IDLE;
    pendingInfo_ = nullptr;
    return false;
}

bool OBD2::requestVIN(char* outVin, size_t bufLen, uint32_t timeoutMs) {
    // Mode 09 PID 02 response payload is [0x49, 0x02, NODI, <17 ASCII
    // VIN chars>] = 20 bytes -- always needs a null terminator on top
    // of the 17 actual characters, so bail early rather than reading
    // a multi-frame response we can't return anyway.
    if (outVin == nullptr || bufLen < 18) {
        return false;
    }
    if (state_ != QueryState::IDLE) {
        return false; // don't collide with an in-flight core-PID poll
    }

    if (!sendModePidRequest(OBD_FUNCTIONAL_REQUEST_ID, MODE_VEHICLE_INFO, PID_VIN)) {
        return false;
    }

    uint8_t  buffer[MAX_ISOTP_PAYLOAD];
    uint16_t expectedLen = 0;
    uint16_t receivedLen = 0;
    uint8_t  expectedSN  = 1; // ISO-TP CF sequence numbers start at 1, wrap 1..15,0,1...
    uint32_t responderId = 0;
    bool     haveFirstFrame = false;

    const uint32_t deadline = millis() + timeoutMs;

    while (millis() < deadline) {
        CANFrame frame;
        if (!transport_.receiveFrame(frame)) {
            continue;
        }
        if (frame.id < OBD_RESPONSE_ID_MIN || frame.id > OBD_RESPONSE_ID_MAX) {
            continue; // not an ECU response frame
        }
        if (haveFirstFrame && frame.id != responderId) {
            continue; // ignore other ECUs once we've locked onto one
        }
        if (frame.dlc < 1) {
            continue;
        }

        const uint8_t pci = frame.data[0];
        const uint8_t frameType = (pci >> 4) & 0x0F;

        if (!haveFirstFrame && frameType == ISOTP_TYPE_SF) {
            // Some ECUs might squeeze a short response into a single
            // frame (e.g. if NODI/VIN encoding is shorter than
            // expected) -- handle it rather than assume multi-frame is
            // mandatory. Payload = [respMode, pid, ...data], same
            // layout as tryParseResponse uses for core PIDs.
            const uint8_t payloadLen = pci & 0x0F;
            if (payloadLen < 3 || frame.data[1] != (MODE_VEHICLE_INFO | 0x40) || frame.data[2] != PID_VIN) {
                continue;
            }
            const uint8_t dataLen = payloadLen - 3; // after mode+pid+NODI
            const uint8_t copyLen = (dataLen < bufLen - 1) ? dataLen : static_cast<uint8_t>(bufLen - 1);
            for (uint8_t i = 0; i < copyLen; ++i) {
                outVin[i] = static_cast<char>(frame.data[4 + i]);
            }
            outVin[copyLen] = '\0';
            return true;
        }

        if (!haveFirstFrame && frameType == ISOTP_TYPE_FF) {
            expectedLen = static_cast<uint16_t>(((pci & 0x0F) << 8) | frame.data[1]);
            if (expectedLen < 3 || expectedLen > MAX_ISOTP_PAYLOAD) {
                return false; // malformed or larger than we're willing to buffer
            }
            if (frame.data[2] != (MODE_VEHICLE_INFO | 0x40) || frame.data[3] != PID_VIN) {
                continue; // FF for something else entirely -- ignore, keep waiting
            }

            // FF's payload occupies data[2..7] -- 6 bytes -- containing
            // [mode, pid, NODI, VIN[0], VIN[1], VIN[2]] for a 20-byte
            // total payload (the remaining 14 VIN-ish bytes arrive
            // across 2 Consecutive Frames, 7 bytes each).
            const uint16_t firstChunk = (expectedLen < 6) ? expectedLen : 6;
            for (uint16_t i = 0; i < firstChunk; ++i) {
                buffer[i] = frame.data[2 + i];
            }
            receivedLen = firstChunk;
            responderId = frame.id;
            haveFirstFrame = true;

            // Send Flow Control back to this specific ECU. Physical
            // request ID = response ID - 0x8 (0x7E8->0x7E0 etc) -- the
            // conventional pairing for the vast majority of vehicles,
            // not a guarantee per ISO 15765-4. FS=CTS, BS=0 (send
            // everything, no further FC needed), STmin=0 (no minimum
            // gap) -- see design note on why BS=0 is sufficient for
            // VIN's size.
            CANFrame fc;
            fc.id = responderId - 0x8;
            fc.dlc = 8;
            fc.data[0] = (ISOTP_TYPE_FC << 4) | ISOTP_FC_CONTINUE_TO_SEND;
            fc.data[1] = 0x00; // BS
            fc.data[2] = 0x00; // STmin
            for (int i = 3; i < 8; ++i) fc.data[i] = 0x00;
            transport_.sendFrame(fc);
            continue;
        }

        if (haveFirstFrame && frameType == ISOTP_TYPE_CF) {
            const uint8_t sn = pci & 0x0F;
            if (sn != expectedSN) {
                return false; // out-of-sequence -- treat as a failed reassembly rather than guess
            }
            const uint16_t remaining = expectedLen - receivedLen;
            const uint16_t chunk = (remaining < 7) ? remaining : 7;
            for (uint16_t i = 0; i < chunk; ++i) {
                buffer[receivedLen + i] = frame.data[1 + i];
            }
            receivedLen += chunk;
            expectedSN = (expectedSN + 1) & 0x0F;

            if (receivedLen >= expectedLen) {
                // Full payload reassembled: buffer = [mode, pid, NODI, <VIN ASCII>].
                const uint16_t vinLen = expectedLen - 3;
                const uint16_t copyLen = (vinLen < bufLen - 1) ? vinLen : static_cast<uint16_t>(bufLen - 1);
                for (uint16_t i = 0; i < copyLen; ++i) {
                    outVin[i] = static_cast<char>(buffer[3 + i]);
                }
                outVin[copyLen] = '\0';
                return true;
            }
            continue;
        }

        // Anything else (stray SF for a different PID, another FF while
        // we're already mid-reassembly, etc) -- ignore and keep waiting.
    }

    return false; // timed out
}

bool OBD2::querySupportedPIDs(uint8_t rangeStartPid, uint32_t& outBitmask, uint32_t timeoutMs) {
    if (state_ != QueryState::IDLE) {
        return false; // don't collide with an in-flight core-PID poll
    }
    if (!sendModePidRequest(OBD_FUNCTIONAL_REQUEST_ID, MODE_CURRENT_DATA, rangeStartPid)) {
        return false;
    }

    const uint32_t deadline = millis() + timeoutMs;
    while (millis() < deadline) {
        CANFrame frame;
        if (!transport_.receiveFrame(frame)) {
            continue;
        }
        if (frame.id < OBD_RESPONSE_ID_MIN || frame.id > OBD_RESPONSE_ID_MAX) {
            continue;
        }
        if (frame.dlc < 1) {
            continue;
        }

        const uint8_t pci = frame.data[0];
        const uint8_t frameType = (pci >> 4) & 0x0F;
        if (frameType != ISOTP_TYPE_SF) {
            continue; // a 4-byte bitmask always fits in a single frame
        }
        const uint8_t payloadLen = pci & 0x0F;
        if (payloadLen != 6) { // mode + pid + 4 bitmask bytes
            continue;
        }
        if (frame.data[1] != (MODE_CURRENT_DATA | 0x40) || frame.data[2] != rangeStartPid) {
            continue; // response to a different query -- keep waiting
        }

        outBitmask = (static_cast<uint32_t>(frame.data[3]) << 24) |
                     (static_cast<uint32_t>(frame.data[4]) << 16) |
                     (static_cast<uint32_t>(frame.data[5]) << 8)  |
                      static_cast<uint32_t>(frame.data[6]);
        return true;
    }

    return false; // timed out
}

bool OBD2::isPidSupported(uint8_t rangeStartPid, uint32_t bitmask, uint8_t pid) {
    // Valid range is (rangeStartPid, rangeStartPid + 32] -- e.g. for
    // rangeStartPid=0x00, that's PIDs 0x01 through 0x20 inclusive.
    // uint16_t math avoids overflow when rangeStartPid is near 0xE0.
    const uint16_t upperBound = static_cast<uint16_t>(rangeStartPid) + 32;
    if (pid <= rangeStartPid || pid > upperBound) {
        return false;
    }
    // PID (rangeStartPid+1) is the MSB of the 32-bit value, PID
    // (rangeStartPid+32) is the LSB -- standard SAE J1979 bit ordering.
    const uint8_t offset = pid - rangeStartPid;       // 1..32
    const uint8_t shiftFromLSB = 32 - offset;         // 31..0
    return (bitmask >> shiftFromLSB) & 0x1u;
}

bool OBD2::checkCorePIDSupport(uint8_t& outUnsupportedMask, uint32_t timeoutMs) {
    static_assert(CORE_PID_COUNT <= 8, "outUnsupportedMask is a uint8_t -- widen it if CORE_PIDS grows past 8 entries");

    uint32_t bitmask = 0;
    // Assumes every CORE_PIDS entry falls within PID_SUPPORTED_01_20's
    // range (0x01-0x20) -- true for all 5 today. If a future PID is
    // added above 0x20, this needs a second querySupportedPIDs() call
    // against the appropriate range for that entry.
    if (!querySupportedPIDs(PID_SUPPORTED_01_20, bitmask, timeoutMs)) {
        return false;
    }

    outUnsupportedMask = 0;
    for (size_t i = 0; i < CORE_PID_COUNT; ++i) {
        if (!isPidSupported(PID_SUPPORTED_01_20, bitmask, CORE_PIDS[i].pid)) {
            outUnsupportedMask |= static_cast<uint8_t>(1u << i);
        }
    }
    return true;
}

bool OBD2::clearTimeout() {
    if (state_ != QueryState::TIMED_OUT) {
        return false;
    }
    state_ = QueryState::IDLE;
    pendingInfo_ = nullptr;
    return true;
}

} // namespace obd