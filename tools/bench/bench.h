// ============================================================================
//  tools/bench/bench.h  --  what every part of the bench firmware shares: the safety limits, the
//  state the commands work on, and small helpers. README.md lists the files.
// ============================================================================

#pragma once

#include <Arduino.h>

#include "core/RobotState.h"
#include "mission/MissionParams.h"
#include "motion/MotionControl.h"
#include "motion/MotionPrimitives.h"
#include "sense/Perception.h"
#include "spec/fixed/Hardware.h"

namespace bench
{

// ---- Safety limits ---------------------------------------------------------
// Any wheel, any move: the mission's own, so the fast run's speeds can be tried (600 starved the
// steering of a 650 mm/s approach, 2026-12-09).
constexpr int16_t DUTY_CAP = static_cast<int16_t>(MOTOR_PWM_TOP);
constexpr uint16_t OPEN_MAX_MS = 3000;      // an open-loop run
constexpr uint16_t MOVE_MAX_MS = 20000;     // a closed-loop move: 2100 mm at ~110 mm/s
constexpr float DIST_CAP_MM = 2100.0f;      // 8 tiles and a margin, from where the move began
constexpr float SPEED_CAP_MM_S = 600.0f;    // `s` speed
constexpr float TURN_CAP_DEG = 360.0f;      // `t` angle
constexpr uint16_t FRONT_CUT_MM = 130;      // front reading (axle to wall) at or below: stop
constexpr float FRONT_CUT_MIN_MM_S = 20.0f; // ...while driving forward at least this fast
// The front sensor hears nothing below ~114 mm from the axle (tuning/WallFollow.h), so the cut-off
// needs a reading above that to act on.
static_assert(FRONT_CUT_MM > 114, "the front cut-off sits inside the front sensor's dead zone");
constexpr int16_t PUSH_DUTY = 250;      // open loop: pushing at least this hard...
constexpr uint16_t PUSH_STILL_MS = 600; // ...with neither encoder moving this long: stop
constexpr uint16_t PUSH_GRACE_MS = 300; // a wheel may take this long to break away from rest

constexpr uint16_t MOVE_LOG_MS = 20; // a move or open-loop line this often

// ---- Shared state (defined in main.cpp) ------------------------------------
extern MissionParams g_params; // the explore's moves: `s` and `t` by default
extern MissionParams g_safe;   // the safe run's: `s` and `t` after `use s`
extern MissionParams g_fast;   // the fast run's: `a` and `sf`, `s` and `t` after `use f`
extern MissionParams *g_sel;   // what `s`, `t` and `g` work on (`use`)
extern char g_selName;

extern RobotState g_state;
extern Perceiver g_pc;
extern PerceiveParams g_pp;
extern Perception g_per;
extern bool g_imuPresent;

extern int32_t g_encZeroL; // the counts `z` called zero
extern int32_t g_encZeroR;
extern uint32_t g_tickMaxUs; // slowest tick since the last report

enum class Activity : uint8_t { Idle, Stream, Measure, Capture, Open, Straight, Turn, Check, Arc };
extern Activity g_act;
extern uint32_t g_actStartMs;
extern uint32_t g_lastLogMs;

extern bool g_calInUse; // the perceiver has a calibration
extern bool g_calFromCapture;

// The moves (`o`, `s`, `t`, `a`).
extern MotionControl g_mc;
extern Straight g_straight;
extern float g_moveDist0;
extern float g_moveHeading0;
extern int16_t g_dutyL;
extern int16_t g_dutyR;

// ---- Helpers (helpers.cpp) -------------------------------------------------
int16_t clampDuty(long d);
int16_t clampDuty16(int16_t d);
int32_t encL();
int32_t encR();
bool usValid(uint8_t bit);
bool parseLong(const char *tok, long &out);
bool parseFloat(const char *tok, float &out);
void printCsv(int32_t v);
void printCsvF(float v, uint8_t digits);

} // namespace bench
