OBDTransport should only speak raw CAN frames
---
ISO-TP (ISO 15765-2) is an automotive transport protocol used to transmit messages longer than the standard 8-byte (Classical CAN) or 64-byte (CAN FD) payload limits.
---
ISO 15765-2,[1] or ISO-TP (Transport Layer), is an international standard for sending data packets over a CAN bus.
---
## Need to revisit
- Single-request-at-a-time: flagged in the header comments — fine for now, but worth revisiting once you have real hardware to check whether 5 sequential PID round-trips per cycle is fast enough for your target Hz (mqtt-topics.md says ~5-10Hz for normal mode).
---
In software development and product management, the "happy path" is the ideal, error-free workflow where a user successfully completes a task with no interruptions or invalid inputs.

---

## ISO-TP is the Transport layer, while CAN 2.0 is the data link layer

Why VIN needs multi-frame
A classical CAN frame carries at most 8 data bytes. In ISO-TP, the first byte of every frame is a PCI (protocol control info) byte, so a single frame has room for at most 7 payload bytes. For the core PIDs, that's easily enough — mode + pid + up to 5 data bytes fits fine, which is why RPM/speed/throttle/coolant/load all work with what's already built.
VIN is a 17-character ASCII string. Even after subtracting the mode+pid echo, that's nowhere close to fitting in 7 bytes. So the ECU has to split it across several frames:

First Frame (FF) — PCI high nibble 0x1, announces the total length of what's coming, carries the first 6 payload bytes
Flow Control (FC) — this is the part that makes it fundamentally different from everything built so far: after the FF arrives, we have to send a frame back telling the ECU "clear to send, here's how many frames per block, here's the minimum gap between them" before it'll send the rest. Single-frame PID queries are a clean request→response; multi-frame is request→(FF)→(our FC)→(CF)→(CF)→...
Consecutive Frames (CF) — PCI high nibble 0x2, each carrying up to 7 more payload bytes with a rolling sequence number, until the announced length is reached

That's why "VIN" and "ISO-TP multi-frame" are effectively the same work item wearing two names — VIN is the concrete thing in this project's scope that forces multi-frame to exist. The multi-frame machinery itself (FF/CF/FC reassembly) isn't VIN-specific — once it's built, it'll also be what any future non-core PID needing >7 bytes rides on — but VIN is the thing making it non-optional right now.

---
# CAN (ISO 11898) defines how to send an 8-byte frame over the bus.
# ISO-TP (ISO 15765-2) defines how to package larger messages into those CAN frames.