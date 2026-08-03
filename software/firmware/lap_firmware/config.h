#pragma once
/*
 * config.h — LOCKED design constants for the DRV lane-assist safety supervisor.
 * Sources of truth: software/protocol/PROTOCOL.md and
 * .omo/plans/2026-08-03-lane-assist.md ("Locked Design Constants").
 * Copy, never recompute; change only via plan amendment.
 */

// --- serial link (PROTOCOL.md §1, §6) ---
#define BAUD 115200L            // 8N1 Pi <-> Mega
#define WATCHDOG_MS 250         // any valid Pi frame feeds; expiry ENGAGED -> FAULT(1)
#define MAX_BAD_FRAMES 10       // consecutive bad frames -> FAULT(5)
#define MAX_FRAME_SPAN 35       // hard cap on bytes between '<' and '>' (body + *HH)
#define STATUS_PERIOD_MS 100    // <A,state,pos,fault*HH> @ 10 Hz

// --- motion (plan "Motion", locked) ---
// 200 steps/rev x 8 usteps x 6:1 = 9600 usteps/wheel-rev; decideg x 8/3 = usteps.
#define SETPOINT_LIMIT_DECIDEG 12000
#define SOFT_LIMIT_USTEPS 32000L        // +-12000 decideg x 8/3, from engage-zero
#define RATE_LIMIT_DECIDEG_S 300        // slew-rate limit on setpoint changes
#define RATE_LIMIT_USTEPS_S 800L        // 300 decideg/s x 8/3
#define USTEPS_PER_DECIDEG_NUM 8
#define USTEPS_PER_DECIDEG_DEN 3
#define STEPPER_MAX_SPEED 1600          // usteps/s  (AccelStepper setMaxSpeed)
#define STEPPER_ACCEL 3200              // usteps/s^2 (AccelStepper setAcceleration)

// --- EN node cross-check / e-stop (pins.h net doc) ---
#define EN_MISMATCH_MS 50       // EN_OUT/EN_SENSE disagreement debounce -> latch
#define ESTOP_PROBE_MS 3        // RST e-stop-release probe: EN_OUT LOW blip

// --- proximity watchdog (plan "Proximity", locked) ---
#define PROX_DISENGAGE_MM 1500  // < while ENGAGED -> auto-disengage (NOT latched)
#define PROX_REARM_MM 1700      // re-arm only above this ...
#define PROX_REARM_HOLD_MS 1000 // ... continuously for 1 s
#define DIST_PING_PERIOD_MS 50  // sensor sampling @ 20 Hz (NewPing ping_timer)
#define DIST_MAX_CM 400         // NewPing max range
#define DIST_NO_ECHO_MM 4000    // no-echo reads as far/clear (documented in distance.h)
#define DIST_POT_MAX_MM 4000    // sim pot full-scale (SIM_DISTANCE_POT==1)

// --- buzzer: proximity alert pattern (non-blocking) ---
#define BUZZER_ON_MS 200        // 2 x 200 ms beeps
#define BUZZER_OFF_MS 100
#define BUZZER_PULSES 2

// --- sim override: 0 canonical (HC-SR04/NewPing), 1 in Wokwi synced copy (A0 pot) ---
#ifndef SIM_DISTANCE_POT
#define SIM_DISTANCE_POT 0
#endif

// --- protocol enums (PROTOCOL.md §5; defined here so both the multi-file
//     canonical sketch and the merged single-file Wokwi sketch see them
//     before any function declaration) ---
enum State : uint8_t { ST_DISENGAGED = 0, ST_ENGAGED = 1, ST_FAULT = 2, ST_ESTOP = 3 };
enum Fault : uint8_t {
  FT_NONE = 0, FT_WATCHDOG = 1, FT_ESTOP = 2, FT_PROXIMITY = 3,
  FT_SOFT_LIMIT = 4, FT_PROTOCOL = 5, FT_INTERNAL = 6
};
