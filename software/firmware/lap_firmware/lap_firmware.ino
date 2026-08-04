/*
 * lap_firmware.ino — DRV lane-assist SAFETY SUPERVISOR (Arduino Mega 2560).
 * Canonical firmware. Wire contract: software/protocol/PROTOCOL.md v1.
 * The Pi is UNTRUSTED — every failsafe lives here, none on the Pi.
 *
 * States: DISENGAGED(0) / ENGAGED(1) / FAULT(2) / ESTOP(3), reported in the
 * 10 Hz <A,state,pos,fault*HH> frame. <EVT,code[,info]*HH> fires on fault-edge
 * transitions (codes mirror the fault enum; normal engage/disengage transitions
 * are observable via the A frame and emit no EVT).
 *
 * EN NET — exact behavior (D4 EN_OUT / D5 EN_SENSE / e-stop):
 *   A4988 EN is ACTIVE-LOW with an on-carrier ~100 kΩ pull-DOWN, so a floating
 *   node means ENABLED (unsafe): the node carries an external 10 kΩ pull-up to
 *   5 V. EN_OUT is a push-pull OUTPUT — LOW powers the motor (ENGAGED only),
 *   HIGH freewheels (every non-ENGAGED state; asserted first in setup()).
 *   EN_SENSE is a hi-Z INPUT tap on the SAME node, on the A4988 side of the
 *   e-stop loop. E-stop assertion forces the node HIGH no matter what EN_OUT
 *   drives (sim: NO pushbutton node->VDD; real build: NC switch in series in
 *   the EN_OUT->node path — opening it lets the 10 kΩ pull-up take the node
 *   HIGH). Detection = EN_OUT/EN_SENSE cross-check, debounced EN_MISMATCH_MS:
 *     ENGAGED (driving LOW)  + SENSE HIGH -> node forced HIGH externally =
 *       e-stop asserted -> ESTOP(3), fault ESTOP(2), latched, EN_OUT HIGH.
 *     DISENGAGED (driving HIGH) + SENSE LOW -> node shorted low (driver/wiring
 *       fault; motor may be unexpectedly live) -> ESTOP(3), fault INTERNAL(6),
 *       latched, EN_OUT keeps driving HIGH as best-effort counter-drive.
 *   (This is the item-2/item-7 reconciliation: one detector, the direction of
 *   the mismatch picks the fault code — the ENGAGED-direction mismatch IS the
 *   e-stop detect, per the task parenthetical.)
 *   E-stop RELEASE is invisible while EN_OUT is HIGH (pull-up and button both
 *   read HIGH), so a valid <RST> (engage switch OFF) runs an ESTOP_PROBE_MS
 *   probe: EN_OUT pulls LOW for 3 ms; node LOW = released (latch clears to
 *   DISENGAGED), node HIGH = still asserted (latch holds, EN_OUT back HIGH).
 *   The probe enables the driver <=3 ms with zero queued steps — harmless.
 *   Sim contention note: a held button while EN_OUT drives LOW shorts VDD
 *   through the button into the D4 sink for <= EN_MISMATCH_MS until ESTOP
 *   latches and releases the drive; the real-build NC-series topology has no
 *   such contention.
 *
 * Latch semantics: FAULT/ESTOP are cleared ONLY by a valid <RST> with the
 * engage switch OFF and the e-stop probe passing, or by power cycle. No NAK
 * is sent for an ignored RST — the Pi observes the next A frame (PROTOCOL §3).
 *
 * LEDs: D10 green solid = ENGAGED; D11 red = blink ~5 Hz in FAULT, solid in
 * ESTOP, off otherwise.
 *
 * Timing: loop() never blocks — no delay(), no pulseIn(); AccelStepper::run()
 * is called EVERY iteration (STEP pulses are ignored by the A4988 whenever the
 * EN node is HIGH, so running it while freewheeled is harmless).
 */
#include <AccelStepper.h>
#include "config.h"
#include "pins.h"
#include "proto.h"
#include "distance.h"

AccelStepper stepper(AccelStepper::DRIVER, PIN_STEP, PIN_DIR);
LapParser parser;

State state = ST_DISENGAGED;
Fault fault = FT_NONE;

long sp_cmd_usteps = 0;      // latest accepted setpoint target
long sp_ramped_usteps = 0;   // slew-limited target actually sent to AccelStepper
long ramp_accum_us = 0;      // usteps*us remainder for the slew-rate limiter

unsigned long last_ramp_us = 0;
unsigned long last_valid_ms = 0;    // watchdog feed time (any valid Pi frame)
unsigned long last_status_ms = 0;
unsigned long en_mismatch_ms = 0;   // 0 = EN node currently following EN_OUT
bool estop_probe = false;
unsigned long estop_probe_ms = 0;
bool prox_latched = false;          // proximity trip inhibits re-engage (NOT a fault latch)
unsigned long prox_rearm_ms = 0;    // 0 = distance not continuously above re-arm
uint8_t buzz_phase = 0;             // 0 idle; 1 beep, 2 gap, 3 beep
unsigned long buzz_ms = 0;

static inline void en_power(bool on) { digitalWrite(PIN_EN_OUT, on ? LOW : HIGH); }

void send_event(uint8_t code, const char *info) {
  char body[24];
  if (info) snprintf(body, sizeof body, "EVT,%u,%s", (unsigned)code, info);
  else      snprintf(body, sizeof body, "EVT,%u", (unsigned)code);
  lap_send(body);
}

void latch(State s, Fault f) {  // latched fault/estop entry: cut power, report
  state = s;
  fault = f;
  en_power(false);
  stepper.moveTo(stepper.currentPosition());  // freeze internal target
  send_event((uint8_t)f, nullptr);
}

void disengage() {  // orderly, non-latched transition to DISENGAGED
  state = ST_DISENGAGED;
  en_power(false);
  stepper.moveTo(stepper.currentPosition());
}

void engage() {  // bumpless: re-zero, commanded setpoint 0, then power
  stepper.setCurrentPosition(0);
  sp_cmd_usteps = 0;
  sp_ramped_usteps = 0;
  ramp_accum_us = 0;
  stepper.moveTo(0);
  last_valid_ms = millis();  // one 250 ms grace window for the first Pi frame
  en_power(true);
  state = ST_ENGAGED;
}

void proximity_disengage(uint16_t d) {
  disengage();
  prox_latched = true;
  prox_rearm_ms = 0;
  char info[6];
  snprintf(info, sizeof info, "%u", (unsigned)d);
  send_event((uint8_t)FT_PROXIMITY, info);
  buzz_phase = 1;  // 2x200 ms alert, non-blocking (finished in loop)
  buzz_ms = millis();
  digitalWrite(PIN_BUZZER, HIGH);
}

void handle_msg(const PiMsg &m, unsigned long now) {
  last_valid_ms = now;  // ANY valid frame feeds the watchdog (PROTOCOL §6.1)
  if (m.type == PI_SETPOINT) {
    if (state != ST_ENGAGED) return;  // valid frame, no motion while not engaged
    // Parser already rejected |v| > SETPOINT_LIMIT_DECIDEG (bad frame); the
    // clamp below is the defense-in-depth soft limit (task item 3).
    long u = m.value * USTEPS_PER_DECIDEG_NUM / USTEPS_PER_DECIDEG_DEN;
    if (u > SOFT_LIMIT_USTEPS)       { u = SOFT_LIMIT_USTEPS;  send_event((uint8_t)FT_SOFT_LIMIT, nullptr); }
    else if (u < -SOFT_LIMIT_USTEPS) { u = -SOFT_LIMIT_USTEPS; send_event((uint8_t)FT_SOFT_LIMIT, nullptr); }
    sp_cmd_usteps = u;
  } else if (m.type == PI_RST) {
    // Honored ONLY with engage switch OFF; e-stop release proven by the probe.
    if ((state == ST_FAULT || state == ST_ESTOP)
        && digitalRead(PIN_ENGAGE_SW) == HIGH && !estop_probe) {
      en_power(true);  // probe: node follows LOW only if the e-stop is released
      estop_probe = true;
      estop_probe_ms = now;
    }
  }
}

void setup() {
  pinMode(PIN_EN_OUT, OUTPUT);
  en_power(false);  // freewheel BEFORE anything else can power the motor
  pinMode(PIN_EN_SENSE, INPUT);
  pinMode(PIN_ENGAGE_SW, INPUT_PULLUP);
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
  pinMode(PIN_LED_GRN, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);
  Serial.begin(BAUD);
  stepper.setMaxSpeed(STEPPER_MAX_SPEED);
  stepper.setAcceleration(STEPPER_ACCEL);
  distance_init();
  last_valid_ms = millis();
  last_ramp_us = micros();
}

void loop() {
  const unsigned long now = millis();

  distance_poll();

  // --- serial RX: parse + dispatch (crash-proof; bad frames only counted) ---
  PiMsg m;
  while (Serial.available() > 0) {
    if (parser.feed((uint8_t)Serial.read(), m)) handle_msg(m, now);
  }
  if (parser.bad_consecutive >= MAX_BAD_FRAMES
      && (state == ST_DISENGAGED || state == ST_ENGAGED)) {
    latch(ST_FAULT, FT_PROTOCOL);
  }

  // --- e-stop release probe completion (RST path) ---
  if (estop_probe && now - estop_probe_ms >= ESTOP_PROBE_MS) {
    estop_probe = false;
    const bool released = (digitalRead(PIN_EN_SENSE) == LOW);
    en_power(false);
    if (released) {  // released: node followed EN_OUT LOW
      state = ST_DISENGAGED;
      fault = FT_NONE;
    }  // else still asserted: latch holds
  }

  // --- EN node cross-check (e-stop detect / INTERNAL fault detect) ---
  if (state == ST_ENGAGED || state == ST_DISENGAGED) {
    const bool sense_high = (digitalRead(PIN_EN_SENSE) == HIGH);
    const bool expect_high = (state != ST_ENGAGED);  // EN_OUT driven HIGH then
    if (sense_high == expect_high) {
      en_mismatch_ms = 0;
    } else if (en_mismatch_ms == 0) {
      en_mismatch_ms = now;
    } else if (now - en_mismatch_ms > EN_MISMATCH_MS) {
      en_mismatch_ms = 0;
      if (state == ST_ENGAGED) latch(ST_ESTOP, FT_ESTOP);     // S3: e-stop press
      else                     latch(ST_ESTOP, FT_INTERNAL);  // node shorted low
    }
  }

  // --- watchdog: no valid Pi frame within WATCHDOG_MS while ENGAGED ---
  if (state == ST_ENGAGED && now - last_valid_ms > WATCHDOG_MS) {
    latch(ST_FAULT, FT_WATCHDOG);
  }

  // --- engage switch (INPUT_PULLUP: LOW = engage requested) ---
  const bool engage_req = (digitalRead(PIN_ENGAGE_SW) == LOW);
  if (state == ST_DISENGAGED && engage_req && !prox_latched) engage();
  else if (state == ST_ENGAGED && !engage_req) disengage();

  // --- proximity auto-disengage (non-latching) + hysteresis re-arm ---
  const uint16_t dist_mm = read_distance_mm();
  if (state == ST_ENGAGED && !prox_latched && dist_mm < PROX_DISENGAGE_MM) {
    proximity_disengage(dist_mm);
  }
  if (dist_mm > PROX_REARM_MM) {
    if (prox_rearm_ms == 0) prox_rearm_ms = now;
    else if (now - prox_rearm_ms >= PROX_REARM_HOLD_MS) prox_latched = false;
  } else {
    prox_rearm_ms = 0;
  }

  // --- slew-rate limiter + stepper pump (run() EVERY iteration) ---
  const unsigned long now_us = micros();
  const unsigned long dt_us = now_us - last_ramp_us;
  last_ramp_us = now_us;
  if (state == ST_ENGAGED) {
    ramp_accum_us += (long)RATE_LIMIT_USTEPS_S * (long)dt_us;
    const long budget = ramp_accum_us / 1000000L;
    ramp_accum_us -= budget * 1000000L;
    long diff = sp_cmd_usteps - sp_ramped_usteps;
    if (diff > budget) diff = budget;
    else if (diff < -budget) diff = -budget;
    sp_ramped_usteps += diff;
    stepper.moveTo(sp_ramped_usteps);
  }
  stepper.run();

  // --- 10 Hz status frame: <A,state,pos,fault*HH> ---
  if (now - last_status_ms >= STATUS_PERIOD_MS) {
    last_status_ms = now;
    char body[20];
    const long pos_dd = stepper.currentPosition() * 3L / 8L;  // usteps -> decideg
    snprintf(body, sizeof body, "A,%u,%ld,%u",
             (unsigned)state, pos_dd, (unsigned)fault);
    lap_send(body);
  }

  // --- LEDs: green = ENGAGED; red = blink in FAULT, solid in ESTOP ---
  digitalWrite(PIN_LED_GRN, state == ST_ENGAGED ? HIGH : LOW);
  if (state == ST_FAULT) digitalWrite(PIN_LED_RED, (now / 100) % 2 ? HIGH : LOW);
  else if (state == ST_ESTOP) digitalWrite(PIN_LED_RED, HIGH);
  else digitalWrite(PIN_LED_RED, LOW);

  // --- buzzer pattern: 2 x 200 ms on, 100 ms gap (non-blocking) ---
  if (buzz_phase == 1 && now - buzz_ms >= BUZZER_ON_MS) {
    buzz_phase = 2; buzz_ms = now; digitalWrite(PIN_BUZZER, LOW);
  } else if (buzz_phase == 2 && now - buzz_ms >= BUZZER_OFF_MS) {
    buzz_phase = 3; buzz_ms = now; digitalWrite(PIN_BUZZER, HIGH);
  } else if (buzz_phase == 3 && now - buzz_ms >= BUZZER_ON_MS) {
    buzz_phase = 0; digitalWrite(PIN_BUZZER, LOW);
  }
}
