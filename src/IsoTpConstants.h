#pragma once
#include <cstdint>

namespace obd {

// ISO 15765-2 frame type = high nibble of the PCI (protocol control
// info) byte, which is always the first data byte of an ISO-TP frame.
constexpr uint8_t ISOTP_TYPE_SF = 0x0; // Single Frame       -- data fits in one CAN frame
constexpr uint8_t ISOTP_TYPE_FF = 0x1; // First Frame        -- start of a multi-frame message
constexpr uint8_t ISOTP_TYPE_CF = 0x2; // Consecutive Frame  -- continuation, carries a sequence number
constexpr uint8_t ISOTP_TYPE_FC = 0x3; // Flow Control       -- receiver -> sender, permission to continue

// Flow Control status (low nibble of an FC frame's first byte).
constexpr uint8_t ISOTP_FC_CONTINUE_TO_SEND = 0x0; // "keep sending"
constexpr uint8_t ISOTP_FC_WAIT             = 0x1; // "pause, I'll send another FC when ready" -- unused by us (v1 always CTS)
constexpr uint8_t ISOTP_FC_OVERFLOW         = 0x2; // "abort, message too large" -- unused by us (v1 never issues this)

} // namespace obd