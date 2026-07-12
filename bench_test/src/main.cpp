#include <Arduino.h>
#include <SPI.h>
#include "transports/MCP2515Transport.h"

constexpr int PIN_SCK  = 12;
constexpr int PIN_MOSI = 4;
constexpr int PIN_MISO = 5;
constexpr int PIN_CS   = 13;
constexpr int PIN_INT  = 15;

SPIClass canSPI(FSPI);
obd::MCP2515Transport transport(PIN_CS, PIN_INT, canSPI, CAN_500KBPS, MCP_8MHZ);

void setup() {
    Serial.begin(115200);
    delay(1000);

    canSPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CS);

    bool ok = transport.begin();
    Serial.println(ok ? "transport.begin() OK" : "transport.begin() FAILED");
}

void loop() {}