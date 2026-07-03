# OBD2Lib

ESP32 OBD-II library implementing OBD-II communication over CAN
(ISO 15765-4 transport, ISO 15765-2 / ISO-TP for multi-frame messages).

Built as a standalone PlatformIO library so it can be depended on from a
separate project repo and, longer-term, published independently.

## Status

- [x] `OBDTransport` abstract CAN transport interface
- [x] Core `OBD2` public API (blocking + non-blocking)
- [x] PID metadata table + decode formulas for the 5 core PIDs
      (RPM, speed, throttle position, coolant temp, engine load)
- [x] ISO-TP single-frame request/response parsing
- [ ] ISO-TP multi-frame (First Frame / Consecutive Frame / Flow Control)
      — needed for VIN (Mode 09 PID 02) and the future `all_pids`
      advanced-mode set
- [ ] Concrete transport implementation (MCP2515 or ESP32 TWAI —
      pending hardware decision)
- [ ] `MockTransport` + unit tests under `test/`

## Design

`OBDTransport` only moves raw CAN frames — no OBD-II or ISO-TP semantics.
All PID request framing and response parsing live in `OBD2`. This means a
concrete transport implementation (MCP2515 over SPI, ESP32's built-in
TWAI peripheral, etc.) is a thin adapter with no protocol logic of its
own, and the protocol layer can be developed/tested with a mock
transport before the physical CAN interface is finalized.

See `src/OBD2.h` and `src/OBDTransport.h` for interface documentation.

## Usage (PlatformIO)

As a git dependency, pinned to a released tag:

```ini
lib_deps =
    https://github.com/CHANGEME/OBD2Lib.git#v0.1.0
```

For active co-development against a local checkout instead:

```ini
lib_deps =
    symlink://../OBD2Lib
```