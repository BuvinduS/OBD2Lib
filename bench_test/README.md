# MCP2515 Bring-Up — Bench Test Progress

Scratch tracking doc for `bench_test/`, not part of OBD2Lib itself.
Purpose: hardware bring-up before building `MCP2515Transport`.

---

## Phase 1 — Raw SPI communication ✅ DONE

**Goal:** confirm the ESP32-S3 can talk to the MCP2515 over raw SPI,
independent of any CAN protocol logic or library.

**Result:** `CANSTAT` reads `0x80` after reset (Configuration mode) —
confirmed real hardware communication.

**Pins in use (confirmed working):**
| Signal | GPIO |
|---|---|
| SCK  | 12 |
| MOSI | 4  |
| MISO | 5  |
| CS   | 13 |
| INT  | 15 (wired, **not yet verified**) |

**Note:** original wiring (MOSI-11, MISO-10) failed under the SPI
peripheral specifically, despite passing plain GPIO digitalWrite/read
and a wire-continuity loopback test. Root cause not fully identified —
moved to GPIO 4/5 rather than debug further. Worth remembering if
similar pin-specific SPI oddities show up again on this board.

**Environment notes:**
- Board enumerates as `/dev/ttyACM0`/`ttyACM1` — native USB-CDC via the
  S3's built-in USB-Serial/JTAG, not a separate USB-UART chip.
- Native USB-JTAG is hard-wired to GPIO19/20 — avoid assigning these
  for anything else.
- Manual RST press currently needed for serial monitor output to
  appear after flashing — cosmetic annoyance, not investigated.

---

## Phase 2 — Loopback mode (autowp/arduino-mcp2515) — NEXT

**Goal:** configure the autowp library with the confirmed pins above,
set bit-timing for the 8MHz crystal, enable internal loopback mode,
send a CAN frame, verify it's received back — no live bus required.

**Not started yet.**

---

## Phase 3 — Build `MCP2515Transport`

Concrete `OBDTransport` implementation in OBD2Lib's `src/transports/`,
built against the proven Phase 2 foundation. Not started.

---

## Open item

INT (GPIO 15) has not been SPI/interrupt-tested in isolation yet —
verify before relying on it in Phase 2/3, given the GPIO 10/11 surprise
in Phase 1.