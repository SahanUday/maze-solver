// ============================================================================
// spec/pins/PinMap.h  --  every pin number, as `constexpr`. Analog pins are numbers (A0..A15 =
// 54..69), so no Arduino.h. The robot's wiring (decisions/0029); hardware/shield still routes the
// earlier map.
//
// Reserved: 0, 1 USB serial; 20, 21 I2C. INT2-INT5 are the encoders.
// ============================================================================

#pragma once

#include <stdint.h>

// ---- Encoders ------------------------------------------------------------
// JGA25-370 Hall quadrature. A on the LOWER bit of one port, so a PINx read gives (B<<1)|A.
// Left and right are swapped from decisions/0002 (decisions/0029).
constexpr uint8_t PIN_ENC_L_A = 19; // PD2, INT2
constexpr uint8_t PIN_ENC_L_B = 18; // PD3, INT3
constexpr uint8_t PIN_ENC_R_A = 2;  // PE4, INT4
constexpr uint8_t PIN_ENC_R_B = 3;  // PE5, INT5

// ---- I2C bus (MPU-6050) --------------------------------------------------
// Driven by Wire.h; imu.cpp only clears the internal pull-ups (decisions/0008).
constexpr uint8_t PIN_I2C_SDA = 20; // INT1
constexpr uint8_t PIN_I2C_SCL = 21; // INT0

// ---- Motor drivers --------------------------------------------------------
// Two IBT_2 (BTS7960): RPWM forward, LPWM reverse, R_EN + L_EN tied (low = coast).
constexpr uint8_t PIN_MOTOR_L_RPWM = 6;  // PH3, OC4A
constexpr uint8_t PIN_MOTOR_L_LPWM = 7;  // PH4, OC4B
constexpr uint8_t PIN_MOTOR_L_EN = 8;    // PH5
constexpr uint8_t PIN_MOTOR_R_EN = 10;   // PB4
constexpr uint8_t PIN_MOTOR_R_RPWM = 11; // PB5, OC1A
constexpr uint8_t PIN_MOTOR_R_LPWM = 12; // PB6, OC1B

// ---- Ultrasonic wall sensors ----------------------------------------------
// HC-SR04 x3, fired one at a time.
constexpr uint8_t PIN_US_FRONT_TRIG = 31; // PC6
constexpr uint8_t PIN_US_LEFT_TRIG = 33;  // PC4
constexpr uint8_t PIN_US_RIGHT_TRIG = 35; // PC2

// Echoes on PORTK (PCINT18-20) for interrupt timing; ultrasonic.cpp hand-maps these bits. Left
// and right are crossed relative to the triggers (decisions/0029).
constexpr uint8_t PIN_US_FRONT_ECHO = 64; // A10, PK2
constexpr uint8_t PIN_US_LEFT_ECHO = 66;  // A12, PK4
constexpr uint8_t PIN_US_RIGHT_ECHO = 65; // A11, PK3

// ---- 8-element IR array ---------------------------------------------------
// D1..D8, left to right, on ADC0-7 in order (decisions/0005).
constexpr uint8_t PIN_IR[8] = {54, 55, 56, 57, 58, 59, 60, 61}; // A0..A7

// HIGH = emitters on.
constexpr uint8_t PIN_IR_EMITTER = 36;

// ---- Operator controls ----------------------------------------------------
// Meaning: panel/PanelMode.h.
constexpr uint8_t PIN_BTN_START = 38;            // PULLUP: pressed = LOW
constexpr uint8_t PIN_DIP[4] = {40, 42, 44, 46}; // PULLUP: on = LOW; RUN, FAST, CAL, reserved

// ---- Indicators ------------------------------------------------------------
constexpr uint8_t PIN_LED_STATUS = 22; // green: mode code, working, ended
constexpr uint8_t PIN_LED_ERROR = 24;  // red: settings refused, no calibration, ended badly
