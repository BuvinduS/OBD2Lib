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
- [x] ISO-TP multi-frame (First Frame / Consecutive Frame / Flow
      Control) — `requestVIN()`, Mode 09 PID 02
- [x] PID support discovery (`querySupportedPIDs`, `isPidSupported`,
      `checkCorePIDSupport`) — Mode 01 `0x00`/`0x20`/`0x40`... bitmask
- [x] `MockTransport` (shipped in `src/transports/`)
- [x] Unit tests: 21 tests across 3 PlatformIO native/Unity suites
      (`test_parsing`, `test_isotp`, `test_pid_support`)
- [x] `BasicPolling.ino` example (against `MockTransport`)
- [x] `docs/ISO-TP-explained.md` — conceptual walkthrough of the
      ISO 15765-2 frame types, grounded in this repo's own test bytes
- [ ] `MCP2515Transport` — blocked on physical hardware arriving;
      planned as a separate follow-up once hardware is in hand
- [ ] DTC / Mode 03 / 06 / 07 / 0A — flagged as a possible future
      extension only, not scheduled (see `architecture.md` §3.6 in the
      main project). Mode 04 (clear DTCs) explicitly excluded — no
      vehicle-write functionality planned.

## Design

`OBDTransport` only moves raw CAN frames — no OBD-II or ISO-TP semantics.
All PID request framing and response parsing live in `OBD2`. This means a
concrete transport implementation (MCP2515 over SPI, ESP32's built-in
TWAI peripheral, etc.) is a thin adapter with no protocol logic of its
own, and the protocol layer can be developed/tested with a mock
transport before the physical CAN interface is finalized.

See `src/OBD2.h` and `src/OBDTransport.h` for interface documentation.

### Note for the future `MCP2515Transport` implementation

Should be generic to "any MCP2515 over SPI," not hardcoded to one
board's wiring: CS pin, interrupt pin, SPI bus, and CAN bitrate should
all be constructor parameters rather than compiled-in constants. The
actual pin numbers, crystal frequency (8MHz vs 16MHz breakout variants
affect timing config), and OBD-II connector wiring are specific to the
physical hardware and belong in that follow-up work, not in this file.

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