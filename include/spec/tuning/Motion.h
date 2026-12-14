// ============================================================================
// spec/tuning/Motion.h  --  motion PID, limits, feedforward, tolerances, stuck and stall.
// ============================================================================

#pragma once

#include <stdint.h>

// ---- Motion PID gains ------------------------------------------- [TUNED] --
// On the floor, 2026-10-14.
constexpr float KP_DISTANCE = 4.0f;
constexpr float KI_DISTANCE = 2.0f;
constexpr float KD_DISTANCE = 0.0f;
constexpr float KP_TURN = 4.0f;
constexpr float KI_TURN = 60.0f; // pivoting: must break the wheels loose (they stick below ~160)
constexpr float KI_TURN_HOLD = 8.0f; // driving: a turn-sized integral rings on a straight
constexpr float KD_TURN = 0.5f;

// ---- Motion limits and feedforward ------------------------------ [TUNED] --
// Fit from step responses (docs/calibration/2026-12-07-explore-speed.md).
constexpr float SEARCH_SPEED_MM_S = 200.0f;       // cruise speed while exploring
constexpr float ACCEL_MM_S2 = 500.0f;             // linear acceleration and deceleration
constexpr float TURN_RATE_MAX_DPS = 150.0f;       // in-place turn peak rate
constexpr float TURN_ACCEL_DPS2 = 600.0f;         // in-place turn ramp
constexpr float FEEDFORWARD_PWM_PER_MM_S = 1.15f; // duty counts per mm/s of wheel speed
constexpr float FEEDFORWARD_PWM_PER_DPS = 1.3f;   // duty counts per deg/s of yaw rate
// Friction duty along the speed reference: without it a move stops short and waits seconds for
// the integral. [HOST MODEL] Not measured.
constexpr float FEEDFORWARD_FRICTION_DUTY = 60.0f;
// The right wheel's extra duty on the floor. After the wheels were re-spaced and re-aligned
// (2026-12-14), Section A explored at ~194 mm/s took right/left duty 1.066 (median of 253 cruise
// samples, middle half 1.01-1.12); at 1.2 every leg began with a 2-5 deg pull to the left.
constexpr float FEEDFORWARD_RIGHT_SCALE = 1.07f;

// 0 = no lift: lifting to the start-from-rest duty made turns chatter.
constexpr uint16_t CONTROL_MIN_PWM_L = 0;
constexpr uint16_t CONTROL_MIN_PWM_R = 0;

// ---- Moves ------------------------------------------------------ [TUNED] --
// The front sensor jitters +-4 mm.
constexpr float STEP_TOLERANCE_MM = 8.0f;  // a stop this close to the target counts as arrived
constexpr float TURN_TOLERANCE_DEG = 2.0f; // a turn this close to the target counts as done
constexpr uint16_t TURN_SETTLE_MS = 150;   // ...for this long

// ---- Stuck detection --------------------------------------- [HOST MODEL] --
// No new low in the error for PATIENCE_MS. Must outlast the wheels' break-away (0.8-1.4 s).
constexpr float PROGRESS_MIN_MM = 2.0f;
constexpr float PROGRESS_MIN_DEG = 1.0f;
constexpr uint16_t PATIENCE_MS = 2000; // 0 = off

// ---- Stall protection -------------------------------------- [HOST MODEL] --
// Duty >= STALL_DUTY with no motion for STALL_TIME_MS cuts the motors. Not yet exercised by a
// real stall.
constexpr uint16_t STALL_DUTY = 250; // 0 = disabled
constexpr uint16_t STALL_TIME_MS = 600;
constexpr float STALL_MIN_SPEED_MM_S = 5.0f;
constexpr float STALL_MIN_YAW_DPS = 5.0f;
