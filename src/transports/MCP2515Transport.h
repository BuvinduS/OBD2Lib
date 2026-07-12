#pragma once

#include <Arduino.h>
#include <SPI.h>
#include <mcp2515.h>
#include "OBDTransport.h"

namespace obd {

class MCP2515Transport : public OBDTransport {
public:
    MCP2515Transport(uint8_t csPin, uint8_t intPin, SPIClass& spi,
                      CAN_SPEED bitrate = CAN_500KBPS,
                      CAN_CLOCK clockSpeed = MCP_8MHZ);

    bool begin() override;
    bool sendFrame(const CANFrame& frame) override;
    bool receiveFrame(CANFrame& frame) override;
    bool available() override;

private:
    uint8_t _csPin;
    uint8_t _intPin;
    CAN_SPEED _bitrate;
    CAN_CLOCK _clockSpeed;
    MCP2515 _mcp2515;
};

} // namespace obd