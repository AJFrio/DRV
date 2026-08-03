#pragma once
/*
 * pins.h — Arduino Mega 2560 pin map (LOCKED, plan "Pins (Mega)").
 *
 * D2  STEP        A4988 STEP
 * D3  DIR         A4988 DIR
 * D4  EN_OUT      drives the A4988 EN node (ACTIVE-LOW: LOW=powered, HIGH=freewheel)
 * D5  EN_SENSE    hi-Z digital tap on the SAME EN node (cross-check + e-stop detect)
 * D6  TRIG        HC-SR04 trigger (canonical build)
 * D7  ECHO        HC-SR04 echo (canonical build)
 * D8  ENGAGE_SW   engage switch to GND (INPUT_PULLUP; LOW = engage requested)
 * D9  BUZZER      proximity alert buzzer
 * D10 LED_GRN     ENGAGED indicator
 * D11 LED_RED     FAULT (blink) / ESTOP (solid) indicator
 * A0  DIST_POT    sim distance override pot (SIM_DISTANCE_POT==1 only)
 * D20/D21 SDA/SCL reserved: Acconeer XM125, real build (see distance.h)
 * Serial0 (USB) = Pi link @ BAUD.
 */
#define PIN_STEP 2
#define PIN_DIR 3
#define PIN_EN_OUT 4
#define PIN_EN_SENSE 5
#define PIN_TRIG 6
#define PIN_ECHO 7
#define PIN_ENGAGE_SW 8
#define PIN_BUZZER 9
#define PIN_LED_GRN 10
#define PIN_LED_RED 11
#define PIN_DIST_POT A0
