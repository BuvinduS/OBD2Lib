OBDTransport should only speak raw CAN frames
---
ISO-TP (ISO 15765-2) is an automotive transport protocol used to transmit messages longer than the standard 8-byte (Classical CAN) or 64-byte (CAN FD) payload limits.
---
ISO 15765-2,[1] or ISO-TP (Transport Layer), is an international standard for sending data packets over a CAN bus.
---
## Need to revisit
- Single-request-at-a-time: flagged in the header comments — fine for now, but worth revisiting once you have real hardware to check whether 5 sequential PID round-trips per cycle is fast enough for your target Hz (mqtt-topics.md says ~5-10Hz for normal mode).