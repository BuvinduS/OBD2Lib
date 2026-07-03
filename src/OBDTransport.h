#pragma once
#include <cstdint>
#include <cstddef>

namespace obd {

// Standard OBD-II CAN identifiers per ISO 15765-4 (11-bit addressing).
// 29-bit addressing exists on some vehicles but is out of scope for v1 --
// all core PIDs are readable via the 11-bit functional request below on
// the vast majority of OBD-II-compliant vehicles.
constexpr uint32_t OBD_FUNCTIONAL_REQUEST_ID = 0x7DF; // broadcast request; any ECU may answer
constexpr uint32_t OBD_PHYSICAL_REQUEST_ID   = 0x7E0; // request addressed to ECU 0 specifically
constexpr uint32_t OBD_RESPONSE_ID_MIN       = 0x7E8; // ECU 0 response
constexpr uint32_t OBD_RESPONSE_ID_MAX       = 0x7EF; // ECU 7 response

// A single raw CAN frame. Classic (non-FD) CAN, always 8 data bytes for
// OBD-II traffic -- unused trailing bytes are typically padded by the ECU
// with 0x55 or 0x00, but we don't assume padding value, only `dlc`.
struct CANFrame {
    uint32_t id = 0;
    uint8_t  dlc = 0;
    uint8_t  data[8] = {0};
};

// Abstract CAN transport. Concrete implementations wrap a specific chip
// (MCP2515 over SPI, ESP32 built-in TWAI, etc).
//
// Deliberately minimal and protocol-agnostic: this interface only moves
// raw CAN frames. ISO-TP segmentation/reassembly and OBD-II PID request
// framing live above this layer (in OBD2), so picking a final CAN chip
// later only means writing one small implementation of this interface --
// no protocol code changes.
class OBDTransport {
public:
    virtual ~OBDTransport() = default;

    // One-time hardware init (SPI bus, CAN bitrate -- 500kbps for OBD-II,
    // mode/filters if the chip supports them). Returns false on failure
    // (chip not detected, SPI error, etc). Must be called before send/
    // receive.
    virtual bool begin() = 0;

    // Send a single CAN frame. Returns false if the transport's TX
    // buffer/mailbox is full or the send otherwise fails immediately.
    // Must be non-blocking -- implementations should not spin-wait on
    // hardware ready flags.
    virtual bool sendFrame(const CANFrame& frame) = 0;

    // Non-blocking receive. Returns true and fills `frame` if one was
    // available; returns false otherwise (not an error condition, just
    // "nothing right now"). OBD2::update() polls this every call, so it
    // needs to be cheap.
    virtual bool receiveFrame(CANFrame& frame) = 0;

    // True if at least one frame is waiting to be read. Concrete
    // transports should implement this against their chip's actual
    // interrupt/status flag (e.g. MCP2515's CANINTF register) rather
    // than by peeking with receiveFrame(), since receiveFrame() is
    // expected to consume the frame it returns.
    virtual bool available() = 0;
};

} // namespace obd