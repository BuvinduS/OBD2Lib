# ISO 15765-2 (ISO-TP) Explained
 
This document exists because `OBD2::requestVIN()` is dense with nibble-
level bit twiddling that isn't obvious just from reading the code. If you
understand this document, `src/OBD2.cpp`'s `requestVIN()` function should
read as "oh, that's just doing the thing described above" rather than
looking like arbitrary hex arithmetic.
 
Every byte value used as an example below is taken directly from
`test/test_isotp/test_vin_multiframe.cpp` — this isn't a generic ISO-TP
tutorial with made-up numbers, it's a walkthrough of the exact bytes our
own passing test sends and receives.
 
---
 
## 1. First, a refresher: bytes, nibbles, hex
 
Skip this section if it's old hat — but "nibble" trips a lot of people up
the first time.
 
- A **byte** is 8 bits, and is written as 2 hex digits: `0x1A` is one
  byte (binary `00011010`).
- A **nibble** is half a byte — 4 bits — and is written as 1 hex digit.
  `0x1A` has a **high nibble** of `1` and a **low nibble** of `A`.
- We care about nibbles specifically because ISO-TP packs two different
  pieces of information into a single byte: the frame *type* lives in
  the high nibble, and type-specific data lives in the low nibble (or
  the rest of the frame). Splitting one byte into "top half means X,
  bottom half means Y" is the recurring trick in everything below.
---
 
## 2. The problem ISO-TP solves
 
A CAN frame carries at most 8 data bytes. Full stop — that's a hardware
limit, not a protocol choice. `RPM`, `speed`, `throttle` etc. all fit
comfortably in that (mode + pid + 1-2 data bytes = 4-5 bytes), which is
why the single-frame code (`tryParseResponse` in `OBD2.cpp`) didn't need
any of this.
 
**VIN doesn't fit.** A VIN response is:
 
```
[mode+0x40] [pid] [NODI] [17 ASCII VIN characters]
    1B        1B     1B         17B                = 20 bytes total
```
 
20 bytes can't go in one 8-byte CAN frame. ISO 15765-2 is the standard
that defines how to split a message like this across *several* CAN
frames and reassemble it on the other end — that's the entire point of
the standard, and everything below is really just "how do you split 20
bytes across multiple 8-byte boxes and know how to put them back
together correctly."
 
---
 
## 3. The PCI byte
 
Every ISO-TP frame's **first data byte** is called the PCI byte
(Protocol Control Information). Its high nibble tells you what *kind* of
frame you're looking at:
 
| High nibble | Frame type | Meaning |
|---|---|---|
| `0x0` | **SF** — Single Frame | Everything fits in this one frame |
| `0x1` | **FF** — First Frame | Start of a multi-frame message; more is coming |
| `0x2` | **CF** — Consecutive Frame | Continuation of a multi-frame message |
| `0x3` | **FC** — Flow Control | Sent by the *receiver*, not the sender — "you may continue" |
 
This is the single most important fact in this whole document: **you
determine frame type by looking at `data[0] >> 4`**, nothing else in the
CAN frame (not the CAN ID, not the length) tells you this.
 
In code, this is `frameType = (pci >> 4) & 0x0F` in `OBD2.cpp`.
 
---
 
## 4. Single Frame (SF) — the one you already understand
 
You've already seen this one working (it's what all 5 core PIDs use).
Quick recap since the other 3 types build on the same shape:
 
```
byte:    0      1        2       3      4   5   6   7
        PCI   respMode  pid     A       B   -   -   -
       0x0N
```
 
- PCI = `0x0N` where `N` = number of bytes that follow (mode + pid +
  data), max 7.
- Example from our RPM test: PCI = `0x04` means 4 bytes follow: mode
  (`0x41`), pid (`0x0C`), and 2 data bytes.
Nothing new here — just establishing the pattern before FF/CF/FC layer
more on top of it.
 
---
 
## 5. First Frame (FF) — announcing a message that's too big
 
When the ECU has more than 7 bytes to send (our VIN case: 20 bytes), it
starts with a First Frame instead of a Single Frame:
 
```
byte:      0        1        2      3     4      5      6      7
         PCI      length            mode  pid   NODI   VIN0   VIN1   VIN2
        0x1X    (low byte)
```
 
Two things are different from SF right away:
 
1. **The PCI is 2 bytes, not 1.** The high nibble of byte 0 is `0x1`
   (First Frame), but the *low* nibble of byte 0 plus all of byte 1
   together form a 12-bit **total length** field — the total size of the
   *entire* reassembled message, not just this frame. 12 bits gives you
   a max declarable length of 4095 bytes, way more than a 20-byte VIN
   needs.
2. **Only 6 payload bytes fit**, in `data[2..7]` — 2 bytes were spent on
   the longer PCI, leaving 6 instead of SF's 7.
**Concretely, from our test** (`test_full_multiframe_vin_reassembles_correctly`):
 
```
0x10, 0x14, 0x49, 0x02, 0x01, '1', 'H', 'G'
```
 
- `0x10` → high nibble `0x1` = First Frame, low nibble `0x0` = top 4 bits
  of the length (all zero, since 20 fits in the low byte alone)
- `0x14` → `20` decimal — "the full message is 20 bytes long"
- `0x49, 0x02, 0x01, '1', 'H', 'G'` → the first 6 bytes of that 20-byte
  message: mode+0x40, pid, NODI, and the first 3 VIN characters
In code, this is the length-extraction line:
```cpp
expectedLen = ((pci & 0x0F) << 8) | frame.data[1];
```
`(pci & 0x0F)` isolates the low nibble (top length bits), shifts it up
to make room, and ORs in byte 1 (the rest of the length) — standard
"combine a nibble and a byte into a 12-bit number" bit-packing.
 
We also bounds-check `expectedLen` against `MAX_ISOTP_PAYLOAD` (32) right
here — an ECU (or noise on the bus) claiming an absurd length gets
rejected instead of overflowing our fixed-size reassembly buffer.
 
---
 
## 6. Flow Control (FC) — the part that makes this two-way
 
This is the one genuinely new *behavior*, not just a new byte layout:
**after receiving a First Frame, we (the requester) have to send a frame
back before the ECU will send the rest.** Single-frame PIDs never
required us to send anything mid-exchange — request in, response out,
done. Multi-frame is request → FF → **our FC** → CF → CF → ...
 
```
byte:    0       1     2      3    4    5    6    7
        PCI     BS   STmin    -    -    -    -    -
       0x3S
```
 
- PCI high nibble `0x3` = Flow Control.
- Low nibble = **flow status**: `0` = "Continue To Send" (go ahead),
  `1` = "Wait" (pause, I'll send another FC when ready), `2` =
  "Overflow" (abort, too much data). We only ever send `0` — see the
  scope note below.
- Byte 1 = **Block Size (BS)** — how many Consecutive Frames the ECU
  may send before it must stop and wait for *another* FC from us. We
  always send `0`, meaning "no limit, send everything in one go."
- Byte 2 = **STmin** — minimum time gap the ECU must leave between
  Consecutive Frames. We send `0` (no minimum).
**From our test**, after the FF above arrives, we send:
```
0x30, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
```
`0x30` = FC type + CTS status, `BS=0`, `STmin=0`.
 
**Addressing matters here and is easy to get wrong.** The FF arrived
from CAN ID `0x7E8` (one of the ECU response IDs, `0x7E8`-`0x7EF`). Our
FC has to go back to that *specific* ECU using its physical request ID,
which by convention is `response ID - 0x8` → `0x7E0`. This convention
holds for the overwhelming majority of vehicles but isn't a hard
guarantee from the standard itself — worth remembering if this ever
misbehaves against a real ECU, since it's the one addressing assumption
baked into the code (`fc.id = responderId - 0x8` in `OBD2.cpp`).
 
**Scope note:** we always advertise `BS=0`/`STmin=0`, which sidesteps
having to implement "send another FC partway through" (the `BS>0` case).
This is fine for VIN's 20 bytes — it isn't a design limitation we've
carefully avoided so much as "we haven't needed it yet." A future PID
with a much larger payload might need it.
 
---
 
## 7. Consecutive Frame (CF) — the rest of the data
 
```
byte:    0      1    2    3    4    5    6    7
        PCI    D0   D1   D2   D3   D4   D5   D6
       0x2N
```
 
- PCI high nibble `0x2` = Consecutive Frame.
- Low nibble `N` = **sequence number**, starting at `1` for the first
  CF after an FF (not `0`!), incrementing `2, 3, ... 15, 0, 1, 2...` —
  it's a 4-bit rolling counter, so it wraps back to `0` after `15`.
- All 7 remaining bytes (`data[1..7]`) are payload — no length field
  needed here, since the *total* length was already announced in the FF.
**From our test**, the two CFs are:
```
0x21, 'C', 'M', '8', '2', '6', '3', '3'   // SN=1, VIN chars 3-9
0x22, 'A', '0', '0', '4', '3', '5', '2'   // SN=2, VIN chars 10-16
```
`0x21` and `0x22` — sequence numbers 1 and 2. We check every incoming
CF's sequence number against what we expect
(`if (sn != expectedSN) return false;`) — if a frame got dropped or
reordered on the bus, the sequence numbers won't line up, and we bail
out rather than silently reassembling garbage.
 
After the second CF, we've received all `20` bytes the FF promised
(`6 + 7 + 7 = 20`), so reassembly is complete.
 
---
 
## 8. The whole exchange, start to finish
 
Putting all of the above together — this is the literal sequence of CAN
frames in `test_full_multiframe_vin_reassembles_correctly`:
 
| Step | Direction | CAN ID | Bytes | What it means |
|---|---|---|---|---|
| 1 | us → ECU | `0x7DF` | `02 09 02 00 00 00 00 00` | SF request: Mode 09, PID 02 (give me the VIN) |
| 2 | ECU → us | `0x7E8` | `10 14 49 02 01 31 48 47` | FF: 20 bytes total coming; first chunk = mode, pid, NODI, `'1' 'H' 'G'` |
| 3 | us → ECU | `0x7E0` | `30 00 00 00 00 00 00 00` | FC: continue, no block limit, no delay |
| 4 | ECU → us | `0x7E8` | `21 43 4D 38 32 36 33 33` | CF #1 (SN=1): `'C' 'M' '8' '2' '6' '3' '3'` |
| 5 | ECU → us | `0x7E8` | `22 41 30 30 34 33 35 32` | CF #2 (SN=2): `'A' '0' '0' '4' '3' '5' '2'` |
 
Reassembled payload: `49 02 01` + `"1HGCM82633A004352"` → strip off
mode/pid/NODI → **VIN = `1HGCM82633A004352`**.
 
---
 
## Glossary
 
| Term | Meaning |
|---|---|
| **PCI** | Protocol Control Info — the first byte(s) of an ISO-TP frame, encoding frame type + type-specific fields |
| **SF** | Single Frame — whole message fits in one CAN frame |
| **FF** | First Frame — start of a multi-frame message, announces total length |
| **CF** | Consecutive Frame — continuation frame, carries a sequence number |
| **FC** | Flow Control — sent by the receiver back to the sender, controls pacing |
| **SN** | Sequence Number — 4-bit rolling counter on Consecutive Frames, starts at 1 |
| **BS** | Block Size — how many CFs may be sent before another FC is required (we always use 0 = unlimited) |
| **STmin** | Separation Time minimum — minimum gap between CFs (we always use 0 = none) |
| **NODI** | Number Of Data Items — a byte in Mode 09 responses indicating how many of the requested info items follow (VIN response always has exactly 1) |
 
## Where this lives in code
 
- `src/IsoTpConstants.h` — the frame-type and flow-status constants named above
- `src/OBD2.cpp`, `requestVIN()` — the full send/receive/reassembly implementation
- `test/test_isotp/test_vin_multiframe.cpp` — the exact byte sequences walked through in §8, plus edge cases (oversized length, out-of-sequence CF, timeout, undersized output buffer)