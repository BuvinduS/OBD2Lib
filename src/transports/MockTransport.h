#pragma once
#include "../OBDTransport.h"
#include <deque>
#include <vector>

namespace obd {

// In-memory OBDTransport for unit tests and for developing/testing OBD2
// (or code built on top of it) before real CAN hardware is wired up.
//
// Usage pattern: enqueueRxFrame() to stage a frame that receiveFrame()
// will hand back on the next call (simulating an ECU response arriving);
// sentFrames() captures everything OBD2 transmitted via sendFrame() so
// tests can assert on exactly what was requested.
//
// Not Arduino/hardware-specific in any way, so this compiles equally
// under the `native` PlatformIO platform (tests) and as a real ESP32
// build target if someone wants to run OBD2 against canned data on
// actual hardware (e.g. to isolate a bug from the CAN bus itself).
class MockTransport : public OBDTransport {
public:
    bool begin() override {
        beginCalled_ = true;
        return beginShouldSucceed_;
    }

    bool sendFrame(const CANFrame& frame) override {
        if (!sendShouldSucceed_) {
            return false;
        }
        sent_.push_back(frame);
        return true;
    }

    bool receiveFrame(CANFrame& frame) override {
        if (rxQueue_.empty()) {
            return false;
        }
        frame = rxQueue_.front();
        rxQueue_.pop_front();
        return true;
    }

    bool available() override {
        return !rxQueue_.empty();
    }

    // ---- Test/dev control (not part of the OBDTransport interface) ----

    // Stages a frame to be returned by the next receiveFrame() call.
    // Call multiple times to queue several frames in order.
    void enqueueRxFrame(const CANFrame& frame) { rxQueue_.push_back(frame); }
    void clearRxQueue() { rxQueue_.clear(); }

    const std::vector<CANFrame>& sentFrames() const { return sent_; }
    void clearSentFrames() { sent_.clear(); }

    // Force begin()/sendFrame() to fail, to test OBD2's handling of a
    // transport that's unavailable or backed up.
    void setBeginShouldSucceed(bool ok) { beginShouldSucceed_ = ok; }
    void setSendShouldSucceed(bool ok) { sendShouldSucceed_ = ok; }
    bool wasBeginCalled() const { return beginCalled_; }

private:
    std::deque<CANFrame>  rxQueue_;
    std::vector<CANFrame> sent_;
    bool beginShouldSucceed_ = true;
    bool sendShouldSucceed_  = true;
    bool beginCalled_        = false;
};

} // namespace obd