#include "MCP2515Transport.h"
#include <cstring>

namespace obd {

MCP2515Transport::MCP2515Transport(uint8_t csPin, uint8_t intPin, SPIClass& spi,
                                    CAN_SPEED bitrate, CAN_CLOCK clockSpeed)
    : _csPin(csPin), _intPin(intPin),
      _bitrate(bitrate), _clockSpeed(clockSpeed),
      _mcp2515(csPin, 10000000, &spi) {
}

bool MCP2515Transport::begin() {
    pinMode(_csPin, OUTPUT);
    digitalWrite(_csPin, HIGH);

    _mcp2515.reset();
    if (_mcp2515.setBitrate(_bitrate, _clockSpeed) != MCP2515::ERROR_OK) {
        return false;
    }
    return _mcp2515.setNormalMode() == MCP2515::ERROR_OK;
}

bool MCP2515Transport::sendFrame(const CANFrame& frame) {
    if (frame.dlc > 8) {
        return false;
    }

    struct can_frame txFrame;
    txFrame.can_id  = frame.id;
    txFrame.can_dlc = frame.dlc;
    memcpy(txFrame.data, frame.data, frame.dlc);

    return _mcp2515.sendMessage(&txFrame) == MCP2515::ERROR_OK;
}

bool MCP2515Transport::receiveFrame(CANFrame& frame) {
    struct can_frame rxFrame;
    if (_mcp2515.readMessage(&rxFrame) != MCP2515::ERROR_OK) {
        return false;
    }
    if (rxFrame.can_dlc > 8) {
        return false;
    }

    frame.id  = rxFrame.can_id;
    frame.dlc = rxFrame.can_dlc;
    memcpy(frame.data, rxFrame.data, rxFrame.can_dlc);
    return true;
}

bool MCP2515Transport::available() {
    return _mcp2515.checkReceive();
}

} // namespace obd