// ============================================================================
//  spec/tuning/Motion.h  --  distance and turn PID, speed limits, feedforward, move tolerances,
//  stall.
// ============================================================================

#pragma once

#include <stdint.h>

#include "spec/measurements/Robot.h"

// ---- Motion PID gains ------------------------------------------- [TUNED] --
// Tuned on the floor, 2026-10-14. Duty counts per mm and per deg; KD_TURN per deg/s.
constexpr float KP_DISTANCE = 4.0f;
constexpr float KI_DISTANCE = 2.0f;
constexpr float KD_DISTANCE = 0.0f;
constexpr float KP_TURN = 4.0f;
constexpr float KI_TURN = 60.0f; // pivoting: must break the wheels loose (they stick below ~160)
constexpr float KI_TURN_HOLD = 8.0f; // driving: a turn-sized integral rings on a straight
constexpr float KD_TURN = 0.5f;

// ---- Motion limits and feedforward ------------------------------ [TUNED] --
// Feedforward fit from logged step responses at stepped duty; the linear acceleration is the
// fastest slip-free ramp. Line-following speed and acceleration: tuning/LineFollow.h.
// The cruise speed and the turn limits ran the whole course on the robot; slip at the turn ramp was
// not measured. docs/calibration/2026-12-07-explore-speed.md
constexpr float SEARCH_SPEED_MM_S = 200.0f;       // cruise speed while exploring
constexpr float ACCEL_MM_S2 = 500.0f;             // linear acceleration and deceleration
constexpr float TURN_RATE_MAX_DPS = 150.0f;       // in-place turn peak rate
constexpr float TURN_ACCEL_DPS2 = 600.0f;         // in-place turn ramp
constexpr float FEEDFORWARD_PWM_PER_MM_S = 1.15f; // duty counts per mm/s of wheel speed
constexpr float FEEDFORWARD_PWM_PER_DPS = 1.3f;   // duty counts per deg/s of yaw rate
// While rolling (a corner taken as an arc) the yaw feedforward is the wheels' own: their speed
// difference, 1.15 duty per mm/s over half the track (1.71 per deg/s), where the pivot's 1.3 is
// lower, the wheels scrubbing. A gap there lags the heading, and an arc's path with it by 20-30 mm.
// [HOST MODEL] Derived, not measured on the robot: log the duty difference against the gyro in a
// steady arc and set it to that (the arc's open-floor test, ADR 0039).
constexpr float FEEDFORWARD_PWM_PER_DPS_ROLLING =
    FEEDFORWARD_PWM_PER_MM_S * 0.01745329f * (static_cast<float>(TRACK_WIDTH_MM) / 2.0f);
// Friction a rolling wheel must beat, added along the speed reference while it is non-zero. The
// wheels keep going down to duty ~100-120 on the stand but need 160 / 250 to start, so a move
// that ends short of its target stands still and the distance integral (2 duty per mm-second)
// needs seconds to start it again: the host model with those figures stopped 8-12 mm short and
// ended the run in 8 to 46 of 60 starts. Any value from 60 up finished all 60 in the model for
// rolling friction from 60 to 150 duty; larger moves the stop further past the target when the
// wheels roll more freely than assumed. [HOST MODEL] Not measured: log open-loop duty against
// speed with tools/probe `o` and set it to the intercept.
constexpr float FEEDFORWARD_FRICTION_DUTY = 60.0f;
// On the floor the right wheel runs ~20% slower than the left at equal duty (1134 vs 1417
// encoder counts at duty 340); on a stand they match. Multiplies the whole right command.
constexpr float FEEDFORWARD_RIGHT_SCALE = 1.2f;

// What the controller lifts non-zero commands to; 0 = no lift. The measured start duty
// (MOTOR_MIN_PWM_* in measurements/Robot.h) makes a turn chatter around its target.
constexpr uint16_t CONTROL_MIN_PWM_L = 0;
constexpr uint16_t CONTROL_MIN_PWM_R = 0;

// ---- Moves ------------------------------------------------------ [TUNED] --
// Turns took 1.0-1.6 s on the robot (2026-12-07).
// STEP_TOLERANCE_MM: the front sensor jitters +-4 mm and a centre needs ~+-10 mm.
constexpr float STEP_TOLERANCE_MM = 8.0f;  // a stop this close to the target counts as arrived
constexpr float TURN_TOLERANCE_DEG = 2.0f; // a turn this close to the target counts as done
constexpr uint16_t TURN_SETTLE_MS = 150;   // ...for this long

// ---- Stuck detection --------------------------------------- [HOST MODEL] --
// A move is stuck when its error sets no new low (by the minimum step) for PATIENCE_MS of time
// outside tolerance + one step. Move length and speed never trip it. PATIENCE_MS must outlast the
// wheels' break-away at a small residual error (0.8-1.4 s in the host model). Not yet checked on
// the robot: log the longest idle stretch over the 40 turns and some starts from rest, and keep
// PATIENCE_MS well above it.
constexpr float PROGRESS_MIN_MM = 2.0f;
constexpr float PROGRESS_MIN_DEG = 1.0f;
constexpr uint16_t PATIENCE_MS = 2000; // 0 = off

// ---- Stall protection -------------------------------------- [HOST MODEL] --
// Duty >= STALL_DUTY with no motion for STALL_TIME_MS cuts the motors. A moving robot goes past
// that duty (424 exploring, 490 on the line, 2026-12-07), so the speed and yaw limits are what tell
// a stall; stuck at a target the duty sits below ~80. Not yet exercised by a real stall.
constexpr uint16_t STALL_DUTY = 250; // 0 = disabled
constexpr uint16_t STALL_TIME_MS = 600;
constexpr float STALL_MIN_SPEED_MM_S = 5.0f;
constexpr float STALL_MIN_YAW_DPS = 5.0f;
