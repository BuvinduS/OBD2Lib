#include <Arduino.h>
#include <SPI.h>
#include "transports/MCP2515Transport.h"
#include "OBD2.h"

constexpr int PIN_SCK  = 12;
constexpr int PIN_MOSI = 4;
constexpr int PIN_MISO = 5;
constexpr int PIN_CS   = 13;
constexpr int PIN_INT  = 15;

SPIClass canSPI(FSPI);
obd::MCP2515Transport transport(PIN_CS, PIN_INT, canSPI, CAN_500KBPS, MCP_8MHZ);
obd::OBD2 obd2(transport);

unsigned long lastQuery = 0;

void setup() {
    Serial.begin(115200);
    delay(1000);

    canSPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_CS);

    bool transportOk = transport.begin();
    Serial.println(transportOk ? "transport.begin() OK" : "transport.begin() FAILED");

    bool obdOk = obd2.begin();
    Serial.println(obdOk ? "obd2.begin() OK" : "obd2.begin() FAILED");

    Serial.println("Querying core PIDs every 2s...");
}

void loop() {
    if (millis() - lastQuery > 2000) {
        lastQuery = millis();

        float value;

        if (obd2.queryPID(obd::PID_RPM, value)) {
            Serial.print("RPM: ");
            Serial.println(value);
        } else {
            Serial.println("RPM query FAILED");
        }

        if (obd2.queryPID(obd::PID_SPEED, value)) {
            Serial.print("Speed (km/h): ");
            Serial.println(value);
        } else {
            Serial.println("Speed query FAILED");
        }

        if (obd2.queryPID(obd::PID_COOLANT_TEMP, value)) {
            Serial.print("Coolant Temp (C): ");
            Serial.println(value);
        } else {
            Serial.println("Coolant Temp query FAILED");
        }

        Serial.println("---");
    }
}