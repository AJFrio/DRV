#pragma once
/*
 * proto.h — LAP wire codec (Pi -> Mega direction), mirrors
 * software/protocol/PROTOCOL.md and lap_proto.py exactly.
 *
 * Frame grammar: '<' body '*' HH '>' '\n'; HH = XOR-8 of the body bytes,
 * uppercase on encode, either case accepted on decode (compared numerically).
 * Span between '<' and '>' hard-capped at MAX_FRAME_SPAN bytes.
 *
 * Crash-proof byte-fed parser: every rejected unit (garbage run — counted once
 * per contiguous run, abandoned frame on a second '<', oversize span, bad
 * checksum, malformed body, out-of-range setpoint) increments bad_consecutive
 * exactly once and never throws; ANY valid frame resets bad_consecutive.
 */
#include <Arduino.h>
#include "config.h"

enum PiMsgType : uint8_t { PI_NONE = 0, PI_SETPOINT, PI_PING, PI_RST };

struct PiMsg {
  PiMsgType type;
  long value;  // setpoint decideg (PI_SETPOINT only)
};

class LapParser {
  public:
    uint16_t bad_consecutive = 0;

    // Feed one wire byte; returns true (and fills `out`) on a completed VALID frame.
    bool feed(uint8_t b, PiMsg &out) {
      if (!_in_frame) {
        if (b == '<') { _in_frame = true; _garbage_open = false; _span_len = 0; }
        else if (b == '\r' || b == '\n') { /* inter-frame whitespace */ }
        else if (!_garbage_open) { _garbage_open = true; _count_bad(); }
        return false;
      }
      if (b == '<') { _count_bad(); _span_len = 0; return false; }  // abandon + resync
      if (b == '>') { _in_frame = false; return _close_frame(out); }
      _span[_span_len++] = (char)b;
      if (_span_len > MAX_FRAME_SPAN) {  // runaway frame: drop, tail merges into garbage
        _in_frame = false; _garbage_open = true; _span_len = 0; _count_bad();
      }
      return false;
    }

  private:
    char _span[MAX_FRAME_SPAN + 1];
    uint8_t _span_len = 0;
    bool _in_frame = false;
    bool _garbage_open = false;

    void _count_bad() { if (bad_consecutive < 0xFFFF) bad_consecutive++; }

    static int8_t _hex_val(char c) {
      if (c >= '0' && c <= '9') return c - '0';
      if (c >= 'A' && c <= 'F') return c - 'A' + 10;
      if (c >= 'a' && c <= 'f') return c - 'a' + 10;
      return -1;
    }

    static uint8_t _xor8(const char *s, uint8_t n) {
      uint8_t ck = 0;
      for (uint8_t i = 0; i < n; i++) ck ^= (uint8_t)s[i];
      return ck;
    }

    bool _close_frame(PiMsg &out) {
      int8_t sep = -1;  // locate LAST '*' (body never contains '*')
      for (int8_t i = (int8_t)_span_len - 1; i >= 0; i--) {
        if (_span[i] == '*') { sep = i; break; }
      }
      if (sep < 0 || (_span_len - sep - 1) != 2) { _count_bad(); return false; }
      const int8_t hi = _hex_val(_span[sep + 1]), lo = _hex_val(_span[sep + 2]);
      if (hi < 0 || lo < 0) { _count_bad(); return false; }
      if ((uint8_t)(hi * 16 + lo) != _xor8(_span, (uint8_t)sep)) { _count_bad(); return false; }
      return _parse_body(_span, (uint8_t)sep, out);
    }

    bool _parse_body(const char *body, uint8_t n, PiMsg &out) {
      if (n == 4 && memcmp(body, "PING", 4) == 0) return _ok(out, PI_PING, 0);
      if (n == 3 && memcmp(body, "RST", 3) == 0)  return _ok(out, PI_RST, 0);
      if (n >= 4 && body[0] == 'S' && body[1] == ',') {
        for (uint8_t i = 2; i < n; i++) {  // exactly 2 fields: no further commas
          if (body[i] == ',') { _count_bad(); return false; }
        }
        const char *v = body + 2;
        const uint8_t m = n - 2;
        if (m < 2) { _count_bad(); return false; }  // mandatory sign + >=1 digit
        if (v[0] != '+' && v[0] != '-') { _count_bad(); return false; }
        long val = 0;
        for (uint8_t i = 1; i < m; i++) {
          if (v[i] < '0' || v[i] > '9') { _count_bad(); return false; }
          val = val * 10 + (v[i] - '0');
          if (val > SETPOINT_LIMIT_DECIDEG) { _count_bad(); return false; }  // V6 rule
        }
        return _ok(out, PI_SETPOINT, v[0] == '-' ? -val : val);
      }
      _count_bad();
      return false;
    }

    bool _ok(PiMsg &out, PiMsgType t, long v) {
      out.type = t; out.value = v; bad_consecutive = 0;
      return true;
    }
};

// --- Mega -> Pi encoder helpers ---
inline uint8_t lap_xor8(const char *body) {
  uint8_t ck = 0;
  while (*body) ck ^= (uint8_t)*body++;
  return ck;
}

void lap_send(const char *body) {  // '<' body '*' HH '>' '\n', HH uppercase
  char hh[3];
  snprintf(hh, sizeof hh, "%02X", (unsigned)lap_xor8(body));
  Serial.write('<');
  Serial.print(body);
  Serial.write('*');
  Serial.write(hh[0]);
  Serial.write(hh[1]);
  Serial.write('>');
  Serial.write('\n');
}
