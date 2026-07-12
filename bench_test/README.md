# MCP2515 Bring-Up — Bench Test Progress

Scratch tracking doc for `bench_test/`, not part of OBD2Lib itself.

---

## Phase 1 — Raw SPI communication ✅ DONE

**Result:** `CANSTAT` reads `0x80` after reset (Configuration mode) —
confirmed real hardware communication.

**Pins in use (confirmed working):**
| Signal | GPIO |
|---|---|
| SCK  | 12 |
| MOSI | 4  |
| MISO | 5  |
| CS   | 13 |
| INT  | 15 (wired, **still not SPI/interrupt-verified**) |

**Note:** original wiring (MOSI-11, MISO-10) failed under the SPI
peripheral specifically, despite passing plain GPIO and wire-continuity
tests. Root cause not identified — moved to GPIO 4/5.

**Environment notes:**
- Board enumerates as `/dev/ttyACM*` — native USB-Serial/JTAG
  (GPIO19/20 hard-wired, avoid reassigning).
- Manual RST press needed for serial monitor output after flashing —
  cosmetic, not investigated.
- `native` PlatformIO env: use `pio test -e native`, not `pio run
  -e native` — the latter fails to link (`main()`/`millis()` undefined)
  because `src/` is a library with no entry point; this is expected.
- A full `pio run -e esp32-s3-devkitc-1` **from the OBD2Lib root** also
  fails to link (undefined `setup()`/`loop()`) for the same reason —
  use `bench_test/` for any real linkable smoke test.

---

## Phase 2 — Loopback mode (autowp/autowp-mcp2515) ✅ DONE

**Result:** configured 500kbps/8MHz, enabled internal loopback mode,
sent a test frame (`ID=0x123`, `DE AD BE EF`), read it back — exact
match. Proven at the raw autowp-library level, not through
`MCP2515Transport` (that came after, see Phase 3).

---

## Phase 3 — `MCP2515Transport` implementation ✅ BUILT, PARTIALLY TESTED

**Built:** `src/transports/MCP2515Transport.{h,cpp}` — concrete
`OBDTransport`, thin wrapper around `autowp/autowp-mcp2515`. Lives in
`namespace obd`, matches `OBDTransport`'s interface exactly (`begin()`,
`sendFrame()`, `receiveFrame()`, `available()`). Bounds-checks `dlc`
against 8 before any `memcpy`.

**Tested:** constructed against real hardware (pins above), `begin()`
returns `true` — confirms `reset()` → `setBitrate()` → `setNormalMode()`
all succeed over real SPI.

**NOT yet tested:** `sendFrame()`/`receiveFrame()`/`available()` through
this class — no loopback-through-wrapper test was done (deliberate call
— will test directly against real vehicle hardware instead once
available, to avoid double work). This is the actual remaining gap
before Phase 3 can be called fully proven.

**Build config notes:**
- `library.json` / library-root `platformio.ini`: add
  `autowp/autowp-mcp2515` as a dependency; `native` env needs
  `build_src_filter = +<*> -<transports/MCP2515Transport.cpp>` to skip
  compiling this file (no `<SPI.h>`/`<mcp2515.h>` under `native`).
- `bench_test/platformio.ini`: `lib_extra_dirs = ..` lets bench sketches
  `#include "transports/MCP2515Transport.h"` directly from the parent
  library.

---

## Phase 4 — Real vehicle test — NOT STARTED (blocked on hardware access)

**Plan when resumed:**
1. Wire CAN_H → OBD-II pin 6, CAN_L → pin 14. Leave termination jumper
   (J1) **open** — vehicle already terminates the bus at both ends.
2. Ignition on at minimum; engine running is the safer first attempt
   in case this vehicle sleeps the bus with engine off.
3. Exercise `MCP2515Transport`'s actual data path for the first time —
   this doubles as the first real proof of `sendFrame`/`receiveFrame`/
   `available`, since that was deliberately skipped in bench testing.
4. If that works, wire `OBD2::begin()` against it and try a real
   `queryPID()`.

**Vehicle-type notes for that session:**
- Hybrid: same connector/protocol, RPM may legitimately read 0 during
  EV-only operation — not a fault.
- PHEV: same as hybrid, just longer EV-only stretches. Let the ICE run
  at least once before treating a stalled engine-PID query as broken.
- Full EV: likely has a CAN bus/connector but is generally exempt from
  the OBD-II emissions mandate — core PIDs (RPM, coolant temp, engine
  load) may not resolve to anything meaningful. Not a target for this
  library currently.

## Open item

INT (GPIO 15) still not SPI/interrupt-tested in isolation. Not blocking
Phase 4 (polling-based `available()` doesn't need it) — revisit only if
polling overhead becomes a real problem on real hardware.