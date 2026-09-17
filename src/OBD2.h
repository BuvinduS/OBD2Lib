#pragma once
#include "OBDTransport.h"
#include "OBDPids.h"

namespace obd {

enum class QueryState {
    IDLE,       // no request in flight, ready to accept a new one
    WAITING,    // request sent, waiting for a matching response frame
    READY,      // response decoded and waiting in result_ for getResult()
    TIMED_OUT,  // no matching response arrived within timeoutMs
};

// Single-frame-only OBD-II client over an abstract CAN transport.
//
// Handles the 5 core PIDs (RPM, speed, throttle, coolant temp, engine
// load) via ISO 15765-4 single-frame request/response. VIN and anything
// else requiring ISO-TP multi-frame reassembly is intentionally NOT
// implemented yet -- see requestVIN() below.
class OBD2 {
public:
    explicit OBD2(OBDTransport& transport) : transport_(transport) {}

    // Initializes the underlying transport. Call once before any query.
    bool begin() { return transport_.begin(); }

    // ---- Blocking API ----
    // Sends the request and spins calling update() until a response
    // decodes or timeoutMs elapses. Convenient for bring-up/bench
    // testing against a single PID. NOT what the eventual MQTT publisher
    // loop should use for routine polling -- blocking ~50-200ms per PID
    // (comparable round-trip order of magnitude to the ELM327 latency
    // noted in lessons-learned.md, though the exact number here depends
    // on the eventual CAN chip/bus) would stall IMU publishing and MQTT
    // keepalive if called for every PID every loop. Use the non-blocking
    // API for that.
    bool queryPID(uint8_t pid, float& outValue, uint32_t timeoutMs = 1000);

    // ---- Non-blocking API ----
    // Starts a request for `pid`. Returns false immediately if a
    // request is already in flight (state() != IDLE) or if `pid` isn't
    // in the core PID table.
    //
    // Single-request-at-a-time by design for now -- a request queue
    // would let the publisher fire off all 5 core PIDs without waiting
    // for each to resolve, but there's no real timing data yet to size
    // that against (no hardware in hand). Revisit once the publisher's
    // actual loop timing is measurable; the state machine below is
    // structured so adding a small FIFO of pendingPid_ entries later
    // doesn't require reworking the parsing/timeout logic.
    bool requestPID(uint8_t pid);

    // Pumps the transport: drains any available CAN frames looking for
    // a match to the pending request, and checks for timeout. Call this
    // every loop() iteration regardless of whether a request is
    // in-flight (harmless no-op when idle).
    void update();

    QueryState state() const { return state_; }

    // Valid only when state() == READY. Copies the decoded value out
    // and resets state to IDLE, ready for the next requestPID().
    // Returns false (and leaves outValue untouched) if state() != READY.
    bool getResult(float& outValue);

    // ---- VIN (Mode 09 PID 02) ----
    // Blocking-only for now (see OBD2.cpp for why): VIN is a multi-frame
    // ISO-TP exchange (First Frame + Consecutive Frames, with a Flow
    // Control frame we have to send back mid-exchange), a fundamentally
    // different shape from the single request/single response the
    // non-blocking state machine above is built around. Requires
    // state() == IDLE -- can't run concurrently with a core-PID poll.
    // Returns false (leaving outVin untouched) on timeout, a malformed/
    // oversized response, or an out-of-sequence frame.
    bool requestVIN(char* outVin, size_t bufLen, uint32_t timeoutMs = 3000);

    // ---- PID support discovery ----
    // Queries which of the next 32 PIDs after `rangeStartPid` the ECU
    // actually supports (e.g. rangeStartPid = PID_SUPPORTED_01_20 ->
    // learn support for PIDs 0x01-0x20, which covers all 5 core PIDs).
    // Blocking, same reasoning as requestVIN() -- single request/single
    // response, but doesn't fit the non-blocking state machine's
    // float-decode shape. Requires state() == IDLE.
    bool querySupportedPIDs(uint8_t rangeStartPid, uint32_t& outBitmask, uint32_t timeoutMs = 1000);

    // Bit math helper: given a bitmask from querySupportedPIDs() and the
    // rangeStartPid it was queried with, is `pid` supported? Returns
    // false if `pid` isn't actually in that bitmask's range (e.g. asking
    // about PID 0x25 against a bitmask queried with rangeStartPid=0x00).
    static bool isPidSupported(uint8_t rangeStartPid, uint32_t bitmask, uint8_t pid);

    // Convenience wrapper: queries PID_SUPPORTED_01_20 once and checks
    // it against every entry in CORE_PIDS (all 5 currently fall within
    // that range -- see note in OBD2.cpp if that ever changes). Returns
    // false only if the underlying query itself fails (timeout/no
    // response) -- a vehicle simply not supporting some core PIDs is a
    // valid result, reported via outUnsupportedMask, not a failure.
    //
    // outUnsupportedMask: bit i (matching CORE_PIDS[i], e.g. bit 0 ->
    // CORE_PIDS[0]) is set if that PID is NOT supported by this vehicle.
    // A uint8_t is plenty of bits for the current 5-entry table.
    bool checkCorePIDSupport(uint8_t& outUnsupportedMask, uint32_t timeoutMs = 1000);

    // Recovers from a timed-out request, returning to IDLE so the next
    // requestPID() can proceed. No-op (returns false) if state() != TIMED_OUT.
    bool clearTimeout();

private:
    OBDTransport& transport_;
    QueryState    state_ = QueryState::IDLE;
    const OBDPidInfo* pendingInfo_ = nullptr;
    float         result_ = 0.0f;
    uint32_t      requestSentAtMs_ = 0;
    uint32_t      timeoutMs_ = 1000;

    // Fixed-size ISO-TP reassembly buffer for requestVIN(). Sized for
    // VIN's actual payload (mode+pid+NODI+17 ASCII chars = 20 bytes)
    // with headroom, not dynamically allocated -- no heap use on the
    // embedded target.
    static constexpr size_t MAX_ISOTP_PAYLOAD = 32;

    bool sendRequestFrame(const OBDPidInfo& info);
    bool sendModePidRequest(uint32_t canId, uint8_t mode, uint8_t pid);

    // Checks whether `frame` is a valid single-frame positive response
    // to `info`'s request, and decodes it into outValue if so. Returns
    // false for anything that isn't a match (wrong PID, negative
    // response 0x7F, multi-frame first-frame PCI, frame from outside
    // the 0x7E8-0x7EF response range, etc) -- callers should keep
    // draining frames rather than treat a non-match as an error.
    bool tryParseResponse(const CANFrame& frame, const OBDPidInfo& info, float& outValue);
};

} // namespace obd