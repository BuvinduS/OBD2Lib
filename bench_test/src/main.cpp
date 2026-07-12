#include <Arduino.h>
#include <SPI.h>
#include <mcp2515.h>

constexpr int PIN_SCK  = 12;
constexpr int PIN_MOSI = 4;
constexpr int PIN_MISO = 5;
constexpr int PIN_CS   = 13;

SPIClass canSPI(FSPI);
MCP2515 mcp2515(PIN_CS, 10000000, &canSPI); // CS pin, SPI clock speed, SPI instance

void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(PIN_CS, OUTPUT);
  digitalWrite(PIN_CS, HIGH);
  canSPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CS);

  mcp2515.reset();
  mcp2515.setBitrate(CAN_500KBPS, MCP_8MHZ);
  mcp2515.setLoopbackMode();

  Serial.println("MCP2515 configured: 500kbps, 8MHz crystal, loopback mode.");

  // Build and send a test frame
  struct can_frame testFrame;
  testFrame.can_id  = 0x123;
  testFrame.can_dlc = 4;
  testFrame.data[0] = 0xDE;
  testFrame.data[1] = 0xAD;
  testFrame.data[2] = 0xBE;
  testFrame.data[3] = 0xEF;

  MCP2515::ERROR sendResult = mcp2515.sendMessage(&testFrame);
  Serial.printf("sendMessage() result: %d (%s)\n", sendResult,
                sendResult == MCP2515::ERROR_OK ? "OK" : "FAIL");

  delay(50); // give the chip a moment to loop the frame back internally

  struct can_frame receivedFrame;
  MCP2515::ERROR readResult = mcp2515.readMessage(&receivedFrame);

  if (readResult == MCP2515::ERROR_OK) {
    Serial.printf("Received frame: ID=0x%03X, DLC=%d, data=",
                  receivedFrame.can_id, receivedFrame.can_dlc);
    for (int i = 0; i < receivedFrame.can_dlc; i++) {
      Serial.printf("%02X ", receivedFrame.data[i]);
    }
    Serial.println();

    bool match = (receivedFrame.can_id == testFrame.can_id) &&
                 (receivedFrame.can_dlc == testFrame.can_dlc) &&
                 (memcmp(receivedFrame.data, testFrame.data, testFrame.can_dlc) == 0);
    Serial.println(match ? "PASS: loopback frame matches what was sent."
                          : "FAIL: received frame doesn't match sent frame.");
  } else {
    Serial.printf("readMessage() result: %d (no frame available)\n", readResult);
  }
}

void loop() {}