#include "OBD2.h"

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

bool OBD2::sendRequestFrame(const OBDPidInfo& info) {
    CANFrame frame;
    frame.id = OBD_FUNCTIONAL_REQUEST_ID;
    frame.dlc = 8;
    // ISO-TP single-frame PCI byte: high nibble 0x0 = single frame,
    // low nibble = number of following payload bytes. Payload here is
    // just [mode, pid] = 2 bytes.
    frame.data[0] = 0x02;
    frame.data[1] = info.mode;
    frame.data[2] = info.pid;
    frame.data[3] = 0x00;
    frame.data[4] = 0x00;
    frame.data[5] = 0x00;
    frame.data[6] = 0x00;
    frame.data[7] = 0x00;
    return transport_.sendFrame(frame);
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

bool OBD2::requestVIN(char* /*outVin*/, size_t /*bufLen*/, uint32_t /*timeoutMs*/) {
    // Deliberately unimplemented until ISO-TP multi-frame (First Frame +
    // Consecutive Frame + Flow Control) reassembly exists -- see the
    // note in OBD2.h and OBDPids.h. Returning false rather than
    // asserting so publisher code written against this signature now
    // fails gracefully (falls back to manual VIN entry, same as the
    // ECU-doesn't-expose-VIN case already handled per architecture.md
    // §2.6) rather than crashing.
    return false;
}

} // namespace obd