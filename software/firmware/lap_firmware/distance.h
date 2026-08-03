#pragma once
/*
 * distance.h — proximity sensor isolation layer (auto-disengage WATCHDOG only;
 * never a navigation input).
 *
 * Interface — the only surface the rest of the firmware sees:
 *   void distance_init();          // once from setup()
 *   void distance_poll();          // every loop(); samples internally @ 20 Hz
 *   uint16_t read_distance_mm();   // latest sample in millimetres
 *
 * Builds:
 *   SIM_DISTANCE_POT==1 (Wokwi synced copy): A0 pot mapped 0..DIST_POT_MAX_MM.
 *     Guaranteed sim path (risk R13: HC-SR04 runtime distance control via MCP
 *     is unverified). Same logic either way.
 *   SIM_DISTANCE_POT==0 (canonical): HC-SR04 on D6 TRIG / D7 ECHO via NewPing
 *     ping_timer — fully async, NO pulseIn(), never starves AccelStepper::run().
 *     No-echo (open space / timeout) reads as DIST_NO_ECHO_MM = far/clear.
 *
 * REAL-BUILD SWAP (documented, not compiled): Acconeer XM125 on D20 SDA /
 *   D21 SCL, I2C addr 0x52. XM125 IO is 3.3 V-max -> MANDATORY level shifter
 *   on both lines; XM125 ships with presence-demo firmware -> flash
 *   `i2c_distance_detector` first. Replace distance_init()/distance_poll()
 *   internals with Wire transactions returning mm; keep the interface above
 *   identical so lap_firmware.ino does not change.
 */
#include <Arduino.h>
#include "config.h"
#include "pins.h"

#if SIM_DISTANCE_POT

static uint16_t _dist_mm = DIST_POT_MAX_MM;

void distance_init() { pinMode(PIN_DIST_POT, INPUT); }

void distance_poll() {
  static unsigned long last_ms = 0;
  const unsigned long now = millis();
  if (now - last_ms >= DIST_PING_PERIOD_MS) {
    last_ms = now;
    _dist_mm = (uint16_t)((analogRead(PIN_DIST_POT) * (long)DIST_POT_MAX_MM) / 1023L);
  }
}

#else

#include <NewPing.h>

NewPing _sonar(PIN_TRIG, PIN_ECHO, DIST_MAX_CM);
volatile uint16_t _dist_mm = DIST_NO_ECHO_MM;

void _echo_check() {  // runs in NewPing timer-ISR context — keep it short
  if (_sonar.check_timer()) {
    const unsigned int us = _sonar.ping_result;  // 0 == NO_ECHO
    // 57 us/cm round-trip (NewPing US_ROUNDTRIP_CM): mm = us * 10 / 57
    _dist_mm = us ? (uint16_t)((unsigned long)us * 10UL / 57UL)
                  : (uint16_t)DIST_NO_ECHO_MM;
  }
}

void distance_init() {}  // NewPing constructor owns TRIG/ECHO pin modes

void distance_poll() {
  static unsigned long last_us = 0;
  const unsigned long now = micros();
  if (now - last_us >= (unsigned long)DIST_PING_PERIOD_MS * 1000UL) {
    last_us = now;
    _sonar.ping_timer(_echo_check);
  }
}

#endif

uint16_t read_distance_mm() { return _dist_mm; }
