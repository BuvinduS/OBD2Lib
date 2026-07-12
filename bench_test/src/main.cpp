#include <Arduino.h>
#include <SPI.h>

constexpr int PIN_SCK  = 12;
constexpr int PIN_MOSI = 4;
constexpr int PIN_MISO = 5;
constexpr int PIN_CS   = 13;

constexpr uint8_t INSTR_RESET = 0xC0;
constexpr uint8_t INSTR_READ  = 0x03;
constexpr uint8_t REG_CANSTAT = 0x0E;

SPIClass canSPI(FSPI);
SPISettings mcpSettings(1000000, MSBFIRST, SPI_MODE0);

void mcp2515Reset() {
  canSPI.beginTransaction(mcpSettings);
  digitalWrite(PIN_CS, LOW);
  canSPI.transfer(INSTR_RESET);
  digitalWrite(PIN_CS, HIGH);
  canSPI.endTransaction();
  delay(10);
}

uint8_t readRegister(uint8_t reg) {
  canSPI.beginTransaction(mcpSettings);
  digitalWrite(PIN_CS, LOW);
  canSPI.transfer(INSTR_READ);
  canSPI.transfer(reg);
  uint8_t value = canSPI.transfer(0x00);
  digitalWrite(PIN_CS, HIGH);
  canSPI.endTransaction();
  return value;
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(PIN_CS, OUTPUT);
  digitalWrite(PIN_CS, HIGH);

  canSPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CS);

  mcp2515Reset();

  uint8_t canstat = readRegister(REG_CANSTAT);
  Serial.printf("CANSTAT = 0x%02X\n", canstat);

  uint8_t opmod = (canstat >> 5) & 0x07;
  if (opmod == 0b100) {
    Serial.println("PASS: MCP2515 in Configuration mode after reset. SPI link confirmed.");
  } else {
    Serial.println("FAIL: unexpected CANSTAT value.");
  }
}

void loop() {}