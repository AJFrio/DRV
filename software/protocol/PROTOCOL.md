# DRV Lane-Assist Serial Protocol (LAP) — Contract v1

**Authoritative wire contract** between the Pi 5 vision node and the Arduino Mega
safety supervisor. Reference implementation: `software/protocol/lap_proto.py`
(Python, stdlib only). The Arduino parser (T8 firmware) MUST mirror this document;
the Wokwi sim (T9) replays §8 verbatim.

- Physical: **115200 baud, 8N1**, 3.3/5 V-tolerant UART, Pi 5 ↔ Arduino Mega.
- All frames are printable ASCII plus a trailing `\n`. Max defined frame: 19 body
  bytes; parsers MUST hard-cap the span between `<` and `>` at **35 bytes**
  (body + `*HH`) to bound receive buffers.
- Link budget: worst case ≈ 45 B / 100 ms ≈ **4 %** of 115200 baud.

---

## 1. Frame grammar

```
frame  := '<' body '*' HH '>' '\n'
body   := message-type [',' field]...        -- never contains '<' '>' '*'
HH     := HEXDIGIT HEXDIGIT                  -- XOR-8 of body bytes, uppercase on encode
```

- `<` (0x3C) starts a frame, `>` (0x3E) ends it, `\n` (0x0A) is trailing
  frame whitespace. `\r\n` between frames is tolerated.
- The checksum trailer covers **only the body bytes** — not `<`, `>`, `*`, `\n`.
- Encoders MUST emit uppercase hex; parsers MUST accept either case
  (compare numerically, not lexically).

## 2. Checksum (XOR-8)

```
ck = 0
for each byte b of body:  ck ^= b
HH = ck as 2 hex digits   -- e.g. 0x07 -> "07"
```

**Worked example** — body `S,+00300`:

| byte | char | hex   | running XOR |
|------|------|-------|-------------|
| 1    | `S`  | 0x53  | 0x53        |
| 2    | `,`  | 0x2C  | 0x7F        |
| 3    | `+`  | 0x2B  | 0x54        |
| 4    | `0`  | 0x30  | 0x64        |
| 5    | `0`  | 0x30  | 0x54        |
| 6    | `3`  | 0x33  | 0x67        |
| 7    | `0`  | 0x30  | 0x57        |
| 8    | `0`  | 0x30  | **0x67**    |

→ `<S,+00300*67>\n`  (conformance vector V1)

## 3. Messages — Pi → Arduino

| Type  | Body         | Meaning                                             |
|-------|--------------|-----------------------------------------------------|
| `S`   | `S,±ddddd`   | Steering setpoint in **decideg** (tenths of a degree), relative to engage-zero. Range **±12000** (±1200.0°). Sign mandatory; encoder emits exactly 5 zero-padded digits (`+00300`). |
| `PING`| `PING`       | Keepalive. Feeds the watchdog; no motion effect.    |
| `RST` | `RST`        | Request fault/ESTOP latch clear. Honored ONLY with engage switch OFF and e-stop released; otherwise ignored (no NAK is sent — observe the `A` frame). |

Field rules:

- `S` value: parsers MUST accept 1–5 digits after the mandatory sign and MUST
  reject |value| > 12000 **even when the checksum is valid**. Encoders MUST
  reject out-of-range values before they reach the wire (`ValueError`).
- A valid `S`, `PING`, or `RST` all feed the watchdog equally (§6).

## 4. Messages — Arduino → Pi

| Type  | Body                | Rate / trigger                              |
|-------|---------------------|---------------------------------------------|
| `A`   | `A,state,pos,fault` | **10 Hz** (100 ms period), always on.       |
| `EVT` | `EVT,code[,info]`   | Asynchronous, on state/fault transitions.   |

`A` fields:

| field | format | meaning |
|-------|--------|---------|
| `state` | bare digit 0–3 | supervisor state enum (§5). Out-of-enum ⇒ frame malformed. |
| `pos`   | decimal integer, `-` only when negative (Arduino print-style, no padding, no `+`). Not range-checked by parsers — it is telemetry, not a command. | wheel position in decideg vs engage-zero |
| `fault` | bare digit 0–6 | latched fault enum (§5). Out-of-enum ⇒ frame malformed. |

`EVT` fields: `code` bare digits (codes 0–6 are defined and mirror the fault
enum; parsers MUST accept and pass through any non-negative code so newer
firmware does not break older Pis — consumers ignore unknown codes). `info` is
optional free text: 1+ printable ASCII chars, never containing `,` `<` `>` `*`
CR or LF (e.g. `<EVT,3,1500*70>` = PROXIMITY event, last distance 1500 mm).

## 5. Enums

**State** (`A` field 1):

| value | name        | meaning                                        |
|-------|-------------|------------------------------------------------|
| 0     | DISENGAGED  | motor ENABLE cut; driver has full control      |
| 1     | ENGAGED     | closed-loop tracking of `S` setpoints          |
| 2     | FAULT       | latched fault; motor cut; needs `RST` or power cycle |
| 3     | ESTOP       | e-stop latched; motor cut; needs `RST` + e-stop released, or power cycle |

**Fault** (`A` field 3; defined `EVT` codes):

| value | name      | cause                                             |
|-------|-----------|---------------------------------------------------|
| 0     | NONE      | —                                                 |
| 1     | WATCHDOG  | no valid Pi frame within 250 ms                   |
| 2     | ESTOP     | e-stop input asserted                             |
| 3     | PROXIMITY | mmWave/ultrasonic distance < 1500 mm (re-arm > 1700 mm + 1 s) |
| 4     | SOFT_LIMIT | commanded position would exceed ±12000 decideg   |
| 5     | PROTOCOL  | 10 consecutive bad frames (§6)                    |
| 6     | INTERNAL  | firmware invariant violated (e.g. EN_SENSE cross-check) |

## 6. Timing & supervision rules

1. **Watchdog 250 ms**: ANY valid Pi→Arduino frame (`S`, `PING`, or `RST`)
   feeds it. Expiry while ENGAGED ⇒ FAULT(1), latched, motor cut.
2. **Bad-frame counter**: 10 **consecutive** bad frames ⇒ FAULT(5), latched.
   A frame is *bad* when it fails checksum, is malformed (unknown type, wrong
   field count/shape, out-of-enum state/fault), carries an out-of-range
   setpoint, is abandoned (a new `<` arrives before `>`), exceeds the 35-byte
   span cap, or is line garbage (a contiguous garbage run outside any frame
   counts as ONE bad frame). ANY valid frame resets the consecutive count.
3. **Nominal rates**: vision emits `S` at 10 Hz while ENGAGED (else `PING` at
   ≥ 4 Hz to hold the watchdog); `A` frames stream at 10 Hz regardless.
4. **Reset semantics**: `RST` clears a latch only with engage OFF and e-stop
   released. It is not acked; the Pi confirms via the next `A` frame.
5. **Parser crash-proofing**: receivers MUST NOT throw/reset on bad input;
   rejected units are only counted (Python: `FrameParser.bad_frames`).

## 7. Parser resync rules (both directions)

- Seek `<`; everything before it is garbage (counted once per contiguous run;
  bare `\r`/`\n` between frames is NOT garbage).
- A second `<` before `>` abandons the partial frame (counted) and restarts.
- The frame ends at `>`; checksum and body are validated then. A valid frame
  split across arbitrary byte boundaries MUST still decode exactly once.

## 8. Conformance vectors

Replayed verbatim into the Wokwi sim in T9. `\n` shown escaped; all hex
verified against `lap_proto.compute_checksum`.

| ID | Dir  | Raw bytes (escaped)                  | Body        | HH  | Expected decode / effect                                    |
|----|------|---------------------------------------|-------------|-----|-------------------------------------------------------------|
| V1 | Pi→A | `<S,+00300*67>\n`                     | `S,+00300`  | 67  | `Setpoint(decideg=300)`                                     |
| V2 | Pi→A | `<PING*10>\n`                         | `PING`      | 10  | `Ping()`                                                    |
| V3 | A→Pi | `<A,1,300,0*5F>\n`                    | `A,1,300,0` | 5F  | `Status(state=ENGAGED, pos_decideg=300, fault=NONE)`        |
| V4 | Pi→A | `<S,+00300*00>\n`                     | `S,+00300`  | 00  | **Rejected**: bad checksum (true = 67). bad_frames +1, no output |
| V5 | Pi→A | `\x00\xffGARBAGE<PING*10>\n`          | `PING`      | 10  | `Ping()`; garbage run counted once, resync on `<`           |
| V6 | Pi→A | `<S,+12001*66>\n`                     | `S,+12001`  | 66  | **Rejected**: setpoint out of range despite VALID checksum. bad_frames +1 |
| V7 | Pi→A | `<RST*55>\n`                          | `RST`       | 55  | `Rst()`                                                     |
| V8 | A→Pi | `<EVT,3,1500*70>\n`                   | `EVT,3,1500`| 70  | `Event(code=3, info="1500")`                                |

Supplementary edge vectors: `<S,-12000*61>\n` (negative limit), `<S,+00000*64>\n`
(zero), `<A,0,0,0*5D>\n` (boot status), `<A,2,-12000,4*75>\n` (FAULT, negative
pos, SOFT_LIMIT), `<EVT,1*5A>\n` (event without info).

---

*Ambiguity resolutions vs `.omo/plans/2026-08-03-lane-assist.md` (locked):*
1. The plan text writes the example setpoint `+0300`; the grammar `±ddddd`
   (5 digits) is authoritative — the wire form is `+00300`. Both parse to 300.
2. `A`-frame `pos` is Arduino print-style (no padding, sign only when
   negative), per the plan's acceptance example `<A,0,0,0*HH>`.
3. `EVT` `info` typing is code-specific; transport carries it as an opaque
   ASCII string (consumers parse, e.g. PROXIMITY ⇒ millimetres).
