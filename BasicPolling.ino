// BasicPolling.ino
//
// Demonstrates OBD2's non-blocking polling pattern: round-robin through
// the 5 core PIDs, print each decoded value to Serial as it resolves.
//
// Uses MockTransport rather than real CAN hardware -- there's no
// concrete OBDTransport implementation yet (MCP2515Transport is next).
// This sketch still builds and runs on the ESP32 today: MockTransport
// has no hardware dependency of its own, so this is a legitimate way to
// exercise the request/update/getResult loop before the CAN transport
// exists.
//
// Once MCP2515Transport lands, switching this sketch to real hardware
// is meant to be a one-line change -- swap the `MockTransport transport`
// declaration below for the real one. Nothing else in this file,
// or in OBD2 itself, should need to change. That's the point of the
// OBDTransport abstraction.
//
// NOTE: the "fake ECU" block below (fakeEcuRespond()) only exists
// because there's no real ECU on the other end yet. It goes away
// entirely once real hardware is in the loop -- a real ECU answers on
// its own, nothing needs to feed the transport manually.

#include <OBD2.h>
#include <OBDPids.h>
#include <transports/MockTransport.h>
#include <Arduino.h>

using namespace obd;

MockTransport transport;
OBD2 obd2(transport);

size_t pidIndex = 0;

// Builds a plausible single-frame positive response and queues it on
// the mock transport, standing in for what a real ECU would send back.
// Values are fixed placeholders, not real sensor readings.
void fakeEcuRespond(const OBDPidInfo& info) {
    CANFrame f;
    f.id = 0x7E8;
    f.dlc = 8;

    switch (info.pid) {
        case PID_RPM:
            // A=0x0F, B=0xA0 -> ((15*256)+160)/4 = 1000 rpm
            f.data[0] = 0x04; f.data[1] = info.mode | 0x40; f.data[2] = info.pid;
            f.data[3] = 0x0F; f.data[4] = 0xA0;
            break;
        case PID_SPEED:
            f.data[0] = 0x03; f.data[1] = info.mode | 0x40; f.data[2] = info.pid;
            f.data[3] = 60; // 60 km/h
            break;
        case PID_THROTTLE:
            f.data[0] = 0x03; f.data[1] = info.mode | 0x40; f.data[2] = info.pid;
            f.data[3] = 90; // ~35.3%
            break;
        case PID_COOLANT_TEMP:
            f.data[0] = 0x03; f.data[1] = info.mode | 0x40; f.data[2] = info.pid;
            f.data[3] = 130; // 130-40 = 90 degC
            break;
        case PID_ENGINE_LOAD:
            f.data[0] = 0x03; f.data[1] = info.mode | 0x40; f.data[2] = info.pid;
            f.data[3] = 100; // ~39.2%
            break;
        default:
            return;
    }
    transport.enqueueRxFrame(f);
}

void setup() {
    Serial.begin(115200);
    obd2.begin();
}

void loop() {
    obd2.update();

    // Idle -> kick off the next PID in the round-robin, and (since
    // there's no real ECU yet) immediately stage its fake response.
    if (obd2.state() == QueryState::IDLE) {
        const OBDPidInfo& info = CORE_PIDS[pidIndex];
        if (obd2.requestPID(info.pid)) {
            fakeEcuRespond(info);
        }
    }

    if (obd2.state() == QueryState::READY) {
        float value;
        const OBDPidInfo& info = CORE_PIDS[pidIndex];
        if (obd2.getResult(value)) {
            Serial.print(info.name);
            Serial.print(": ");
            Serial.print(value);
            Serial.print(' ');
            Serial.println(info.unit);
        }
        pidIndex = (pidIndex + 1) % CORE_PID_COUNT;
    } else if (obd2.state() == QueryState::TIMED_OUT) {
        Serial.print("Timed out waiting for ");
        Serial.println(CORE_PIDS[pidIndex].name);
        pidIndex = (pidIndex + 1) % CORE_PID_COUNT;
    }

    delay(200); // just to keep Serial output readable in this demo
}
