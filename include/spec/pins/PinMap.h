// ============================================================================
//  spec/pins/PinMap.h  --  single source of truth for pin assignments.
//
//  Rules:
//    1. Every pin number lives HERE.
//    2. Use `constexpr`, never `#define`.
//    3. Analog pins are numbers (A0..A15 = 54..69), so no Arduino.h. Put the A-name in a comment.
//    4. The robot's PCB routes every pin here (decisions/0029); moving one needs a rewire.
//       hardware/shield still routes the earlier map - see its README.
// ============================================================================

#pragma once

#include <stdint.h>

// ============================================================================
//  SECTION 1 -- PIN ASSIGNMENTS  (Arduino Mega 2560)
//
//  Reserved pins:
//    0, 1     USB serial (Serial0)
//    20, 21   I2C SDA/SCL (MPU-6050)
//
//  Interrupts: INT2-INT5 (D19, D18, D2, D3) are the encoders; INT0/INT1 are
//  the I2C pins. Serial1 (D18/D19) is therefore unavailable.
//
//  [FIXED]    locked in; do not change
//  [PROPOSED] must be confirmed against real wiring
// ============================================================================

// ---- Encoders ------------------------------------------------------------
// JGA25-370 Hall quadrature, 4x decoded on all four transitions. Each motor's A/B sit
// on one AVR port with A on the LOWER bit, so one PINx read yields (B<<1)|A.
// "+" = A leads B; flip per side with ENC_*_INVERT in spec/measurements/Robot.h.
// Left and right sit the other way round from decisions/0002: on the PCB the left
// encoder's cable reaches the D18/D19 header (decisions/0029).
constexpr uint8_t PIN_ENC_L_A = 19; // PD2, INT2
constexpr uint8_t PIN_ENC_L_B = 18; // PD3, INT3
constexpr uint8_t PIN_ENC_R_A = 2;  // PE4, INT4
constexpr uint8_t PIN_ENC_R_B = 3;  // PE5, INT5

// ---- I2C bus (MPU-6050 IMU) ----------------------------------- [FIXED] --
// The bus itself is driven by Wire.h, not by our register code. imu.cpp still
// names both constants: it clears the AVR's internal pull-ups through PORTD
// (decisions/0008), so check-pin-map.py's `registers` rule wants the tie.
constexpr uint8_t PIN_I2C_SDA = 20; // INT1
constexpr uint8_t PIN_I2C_SCL = 21; // INT0

// ---- Motor drivers --------------------------------------------------------
// Two HW-039 / IBT_2 (BTS7960) boards. Per motor: RPWM = forward PWM, LPWM =
// reverse PWM, and R_EN + L_EN tied together on one GPIO (EN low = coast).
// Left on Timer4 (OC4A/OC4B), right on Timer1 (OC1A/OC1B).
constexpr uint8_t PIN_MOTOR_L_RPWM = 6;  // PH3, OC4A
constexpr uint8_t PIN_MOTOR_L_LPWM = 7;  // PH4, OC4B
constexpr uint8_t PIN_MOTOR_L_EN = 8;    // PH5
constexpr uint8_t PIN_MOTOR_R_EN = 10;   // PB4
constexpr uint8_t PIN_MOTOR_R_RPWM = 11; // PB5, OC1A
constexpr uint8_t PIN_MOTOR_R_LPWM = 12; // PB6, OC1B

// ---- Ultrasonic wall sensors ----------------------------------- [FIXED] --
// HC-SR04 x3, front/left/right. Fire one at a time (avoid cross-talk).
// Trig on PORTC: PC6, PC4, PC2, as routed on the PCB (decisions/0029).
constexpr uint8_t PIN_US_FRONT_TRIG = 31; // PC6
constexpr uint8_t PIN_US_LEFT_TRIG = 33;  // PC4
constexpr uint8_t PIN_US_RIGHT_TRIG = 35; // PC2

// Echo on PORTK: PK2, PK3, PK4 = PCINT18-20, so edges can be timestamped by interrupt. On the PCB
// the left echo is A12 and the right A11, crossed relative to their triggers (decisions/0029).
// PORTC has no interrupt capability, so the trigger and echo sides are split.
// ultrasonic.cpp hand-maps these bits; keep all three on PORTK. See decisions/0007-*.md.
constexpr uint8_t PIN_US_FRONT_ECHO = 64; // A10, PK2
constexpr uint8_t PIN_US_LEFT_ECHO = 66;  // A12, PK4
constexpr uint8_t PIN_US_RIGHT_ECHO = 65; // A11, PK3

// ---- 8-element IR array ----------------------------------------- [FIXED] --
// Left to right, D1..D8 -> A0..A7 = ADC0..ADC7 = PF0..PF7. line_sensors drives the ADC
// directly, so keep all 8 channels on ADC0-7 in order. See decisions/0005-*.md.
constexpr uint8_t PIN_IR[8] = {54, 55, 56, 57, 58, 59, 60, 61}; // A0..A7

// Emitter enable. Pin 36 is PC1. HIGH = emitters on, LOW = off.
constexpr uint8_t PIN_IR_EMITTER = 36;

// ---- Operator controls ----------------------------------------- [FIXED] --
// Physical switches - no reprogramming allowed between trials. Meaning: panel/PanelMode.h.
constexpr uint8_t PIN_BTN_START = 38;            // PULLUP: pressed = LOW
constexpr uint8_t PIN_DIP[4] = {40, 42, 44, 46}; // PULLUP: on = LOW; RUN, FAST, CAL, reserved

// ---- Indicators ------------------------------------------------ [FIXED] --
constexpr uint8_t PIN_LED_STATUS = 22; // green: mode code, working, ended
constexpr uint8_t PIN_LED_ERROR = 24;  // red: settings refused, no calibration, ended badly
