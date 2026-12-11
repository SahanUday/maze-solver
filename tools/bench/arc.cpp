// ============================================================================
//  tools/bench/arc.cpp  --  `a`: a corner as the fast run takes it (the mission's arcBegin/arcStep,
//  with no wall steering), and its two settings (`rq`, `la`).
// ============================================================================

#include <stdlib.h>
#include <string.h>

#include "bench.h"
#include "commands.h"
#include "core/MathUtil.h"

namespace bench
{

namespace
{

// `a`: from a tile centre, in to the corner `tiles` ahead, the arc, out to the next centre.
constexpr float ARC_SPEED_MAX_MM_S = 400.0f;
constexpr long ARC_TILES_DEFAULT = 2;
constexpr long ARC_TILES_MAX = 6;
uint8_t g_arcTiles = ARC_TILES_DEFAULT;
constexpr uint16_t ARC_LOG_MS = 20;
enum class ArcLeg : uint8_t { In, Arc, Out };
ArcLeg g_arcLeg = ArcLeg::In;
Arc g_arc;
PlanParams g_arcPlan;          // the move's plan, at the fast run's acceleration
MotionControlParams g_arcCtl;  // the controller, with the rolling feedforward asked for
bool g_arcAtMeasured = false;  // m: into the arc when the robot reaches its entry, not the profile
float g_arcLateMm = 0.0f;      // how far past the entry the robot was when the arc began
float g_arcStartErr = 0.0f;    // heading ref - heading on the arc's first tick
bool g_arcFirst = false;       // the next arc tick is its first
bool g_arcYawMeasured = false; // v: yaw rate from the measured speed
bool g_arcByWall = false;      // w: into the arc by the front wall
int16_t g_arcEntryFront = 0;   // the front reading when the arc began
// w: the front reads ~120 at a centre facing a wall (2026-12-08). Trusted only in the last
// ARC_WALL_WINDOW_MM before the odometer's entry.
constexpr float ARC_FRONT_AT_CENTRE_MM = 120.0f;
constexpr float ARC_WALL_WINDOW_MM = 60.0f;
constexpr float ARC_WALL_LATE_MM = 30.0f;
constexpr int16_t ARC_FRONT_CUT_IN_ARC_MM = 60; // a post swept past in the arc reads close
uint16_t g_arcStillMs = 0;                      // the way out: stood still with the profile ended
constexpr uint16_t ARC_STILL_END_MS = 300;
float g_arcSpeed = 0.0f;
float g_arcRadius = 0.0f;
float g_arcSweep = 0.0f;
float g_arcEndHeadingErr = 0.0f; // heading against the arc's target when the arc ended
float g_arcMaxErr = 0.0f;        // the largest |heading ref - heading| inside the arc
int16_t g_arcInnerMin = 0;       // the inner wheel's lowest duty inside the arc
int16_t g_arcOuterMax = 0;       // the outer wheel's highest duty inside the arc
uint32_t g_arcMs = 0;            // time inside the arc
uint32_t g_arcLegStartMs = 0;

} // namespace

void arcLog(const MotionTarget &t)
{
    if (g_state.timestampMs - g_lastLogMs < ARC_LOG_MS) {
        return;
    }
    g_lastLogMs = g_state.timestampMs;
    Serial.print(F("arc,"));
    Serial.print(g_state.timestampMs - g_actStartMs);
    Serial.print(',');
    Serial.print(g_arcLeg == ArcLeg::In ? 'I' : (g_arcLeg == ArcLeg::Arc ? 'A' : 'O'));
    printCsvF(t.headingRefDeg, 1);
    printCsvF(g_per.motion.headingDeg, 1);
    printCsvF(t.yawRateRefDps, 0);
    printCsvF(g_per.motion.yawRateDps, 0);
    printCsvF(g_per.motion.distMm - g_moveDist0, 0);
    printCsvF(g_per.motion.speedMmS, 0);
    printCsv(g_dutyL);
    printCsv(g_dutyR);
    printCsv(usValid(RobotState::kUsLeft) ? g_state.distLeftMm : 0);
    printCsv(usValid(RobotState::kUsRight) ? g_state.distRightMm : 0);
    printCsv(usValid(RobotState::kUsFront) ? g_state.distFrontMm : 0);
    Serial.println();
}

void arcEnd(const __FlashStringHelper *why)
{
    motorsStop();
    g_act = Activity::Idle;
    const float target = headingWrapDeg(g_moveHeading0 + g_arcSweep);
    Serial.println(F("# arcresult,speed,radius,sweep,tiles,ff,opts,late_mm,start_err,entry_usF,"
                     "arc_ms,end_err,max_err,final_err,inner_min,outer_max,travelled,usL,usR,why"));
    Serial.print(F("arcresult"));
    printCsvF(g_arcSpeed, 0);
    printCsvF(g_arcRadius, 0);
    printCsvF(g_arcSweep, 0);
    printCsv(g_arcTiles);
    printCsvF(g_arcCtl.ffPwmPerDpsRolling, 2);
    Serial.print(',');
    Serial.print(g_arcAtMeasured ? "m" : "");
    Serial.print(g_arcYawMeasured ? "v" : "");
    Serial.print(g_arcByWall ? "w" : "");
    printCsvF(g_arcLateMm, 1);
    printCsvF(g_arcStartErr, 1);
    printCsv(g_arcEntryFront);
    printCsv(static_cast<int32_t>(g_arcMs));
    printCsvF(g_arcEndHeadingErr, 1);
    printCsvF(g_arcMaxErr, 1);
    printCsvF(headingWrapDeg(target - g_per.motion.headingDeg), 1);
    printCsv(g_arcInnerMin);
    printCsv(g_arcOuterMax);
    printCsvF(g_per.motion.distMm - g_moveDist0, 0);
    printCsv(usValid(RobotState::kUsLeft) ? g_state.distLeftMm
                                          : 0); // the side walls where it stopped
    printCsv(usValid(RobotState::kUsRight) ? g_state.distRightMm : 0);
    Serial.print(',');
    Serial.println(why);
}

float g_arcRamp = 0.0f;

void arcBeginCmd(float speed, float radius, float sweep, uint8_t tiles, float ff, const char *opts)
{
    g_arcTiles = tiles;
    g_arcPlan = g_fast.step.plan;
    g_arcCtl = g_fast.control;
    if (ff >= 0.0f) {
        g_arcCtl.ffPwmPerDpsRolling = ff;
    }
    g_arcAtMeasured = opts != nullptr && strchr(opts, 'm') != nullptr;
    g_arcYawMeasured = opts != nullptr && strchr(opts, 'v') != nullptr;
    g_arcByWall = opts != nullptr && strchr(opts, 'w') != nullptr;
    // c: the plain circle, the turn rate jumping at the ends; else the fast run's eased arc.
    g_arcRamp = (opts != nullptr && strchr(opts, 'c') != nullptr) ? 0.0f : g_fast.step.arc.rampFrac;
    g_arcEntryFront = 0;
    g_arcLateMm = 0.0f;
    g_arcStartErr = 0.0f;
    g_arcStillMs = 0;
    g_arcSpeed = speed;
    g_arcRadius = radius;
    g_arcSweep = sweep;
    g_arcEndHeadingErr = 0.0f;
    g_arcMaxErr = 0.0f;
    g_arcInnerMin = 32767;
    g_arcOuterMax = -32767;
    g_arcMs = 0;
    g_moveDist0 = g_per.motion.distMm;
    g_moveHeading0 = g_per.motion.headingDeg;
    const float cruise = g_fast.step.cruiseMmS > speed ? g_fast.step.cruiseMmS : speed;
    straightBegin(g_straight, g_per.motion,
                  static_cast<float>(tiles) * g_params.step.pitchMm - radius, cruise, speed,
                  g_moveHeading0);
    g_arcLeg = ArcLeg::In;
    g_act = Activity::Arc;
    g_actStartMs = g_lastLogMs = g_arcLegStartMs = g_state.timestampMs;
    Serial.println(F("# arc,t_ms,leg(I in A arc O out),heading_ref,heading,yaw_ref,yaw,dist_mm,"
                     "speed,dutyL,dutyR,usL,usR,usF"));
    motorsStart();
}

void arcTick()
{
    MotionTarget target;
    MoveStatus st = MoveStatus::Running;
    if (g_arcLeg == ArcLeg::Arc) {
        st = arcStep(g_arc, g_arcPlan, g_per.motion, CONTROL_LOOP_PERIOD_MS, target);
        // v: the reference heading follows the odometer, so its rate is the measured speed's.
        if (g_arcYawMeasured && target.yawRateRefDps != 0.0f) {
            const float v = g_per.motion.speedMmS > 0.0f ? g_per.motion.speedMmS : 0.0f;
            target.yawRateRefDps =
                (g_arcSweep > 0.0f ? 1.0f : -1.0f) * v / g_arcRadius * ARC_RAD_TO_DEG;
        }
        if (g_arcFirst) {
            g_arcFirst = false;
            g_arcStartErr = headingWrapDeg(target.headingRefDeg - g_per.motion.headingDeg);
        }
    } else {
        st =
            straightStep(g_straight, g_arcPlan, g_per.motion, 0.0f, CONTROL_LOOP_PERIOD_MS, target);
    }
    const MotionOutput out =
        motionControlStep(g_mc, g_arcCtl, target, g_per.motion, CONTROL_LOOP_PERIOD_MS);
    drive(out.left, out.right);
    arcLog(target);

    if (g_arcLeg == ArcLeg::Arc) {
        const float err = absf(headingWrapDeg(target.headingRefDeg - g_per.motion.headingDeg));
        g_arcMaxErr = err > g_arcMaxErr ? err : g_arcMaxErr;
        const bool left = g_arcSweep > 0.0f; // CCW: the left wheel is the inner one
        const int16_t inner = left ? g_dutyL : g_dutyR;
        const int16_t outer = left ? g_dutyR : g_dutyL;
        g_arcInnerMin = inner < g_arcInnerMin ? inner : g_arcInnerMin;
        g_arcOuterMax = outer > g_arcOuterMax ? outer : g_arcOuterMax;
    }

    // m: the robot runs ahead of its profile; into the arc where the robot is, not the profile.
    // w: where the front wall says the entry is, in the last few cm before the odometer's.
    bool atEntry = false;
    if (g_arcLeg == ArcLeg::In && st != MoveStatus::Done) {
        const float toEntry = g_straight.targetMm - g_per.motion.distMm;
        if (g_arcByWall) {
            atEntry =
                (toEntry <= ARC_WALL_WINDOW_MM && usValid(RobotState::kUsFront) &&
                 static_cast<float>(g_state.distFrontMm) <= ARC_FRONT_AT_CENTRE_MM + g_arcRadius) ||
                toEntry <= -ARC_WALL_LATE_MM;
        } else if (g_arcAtMeasured) {
            atEntry = toEntry <= 0.0f;
        }
    }
    if (atEntry) {
        st = MoveStatus::Done;
    }
    // The way out: the profile has ended and the robot stands; it will not creep the last mm.
    if (g_arcLeg == ArcLeg::Out && g_straight.refSpeedMmS == 0.0f &&
        absf(g_per.motion.speedMmS) < 5.0f) {
        g_arcStillMs = static_cast<uint16_t>(g_arcStillMs + CONTROL_LOOP_PERIOD_MS);
        if (g_arcStillMs >= ARC_STILL_END_MS && st != MoveStatus::Done) {
            arcEnd(F("done (stood short of the centre)"));
            return;
        }
    } else {
        g_arcStillMs = 0;
    }

    if (st == MoveStatus::Done) {
        if (g_arcLeg == ArcLeg::In) {
            g_arcLateMm = g_per.motion.distMm - g_straight.targetMm;
            g_arcEntryFront =
                usValid(RobotState::kUsFront) ? static_cast<int16_t>(g_state.distFrontMm) : 0;
            // Begun early or late by m or w: the arc starts here, not at the odometer's entry.
            const float entry =
                (g_arcAtMeasured || g_arcByWall) ? g_per.motion.distMm : g_straight.targetMm;
            arcBegin(g_arc, entry, g_straight.refMm, g_straight.refSpeedMmS, g_arcSpeed,
                     g_arcRadius, g_moveHeading0, g_arcSweep, g_arcRamp, g_fast.step.arc.leadMs);
            g_arcFirst = true;
            g_arcLeg = ArcLeg::Arc;
            g_arcLegStartMs = g_state.timestampMs;
        } else if (g_arcLeg == ArcLeg::Arc) {
            const float heading = headingWrapDeg(g_moveHeading0 + g_arcSweep);
            g_arcEndHeadingErr = headingWrapDeg(heading - g_per.motion.headingDeg);
            g_arcMs = g_state.timestampMs - g_arcLegStartMs;
            straightBeginFrom(g_straight, g_arc.refMm, g_arc.refSpeedMmS,
                              g_arc.targetMm + g_params.step.pitchMm - g_arcRadius - g_arc.refMm,
                              g_arcSpeed, 0.0f, heading);
            g_arcLeg = ArcLeg::Out;
        } else {
            arcEnd(F("done"));
        }
        return;
    }
    const uint32_t ms = g_state.timestampMs - g_actStartMs;
    if (st == MoveStatus::Stuck) {
        arcEnd(g_arcLeg == ArcLeg::Arc ? F("STUCK in the arc (no progress, or heading far off)")
                                       : F("STUCK: no progress"));
    } else if (g_mc.stalled) {
        arcEnd(F("STALLED: pushing, not moving"));
    } else if (ms >= MOVE_MAX_MS) {
        arcEnd(F("TIME CAP"));
    } else if (usValid(RobotState::kUsFront) &&
               g_state.distFrontMm <=
                   (g_arcLeg == ArcLeg::Arc ? ARC_FRONT_CUT_IN_ARC_MM : FRONT_CUT_MM) &&
               g_per.motion.speedMmS > FRONT_CUT_MIN_MM_S) {
        arcEnd(F("FRONT CUT: wall ahead"));
    }
}

void cmdArc(char *a1, char *a2, char *a3, char *a4, char *a5, char *a6)
{
    float v = 0.0f;
    float r = 0.0f;
    float deg = 0.0f;
    long tiles = ARC_TILES_DEFAULT;
    float ff = -1.0f; // not given, or d: the fast run's own
    const bool ffGiven = a5 != nullptr && strcmp(a5, "d") != 0;
    if (!parseFloat(a1, v) || !parseFloat(a2, r) || !parseFloat(a3, deg) ||
        (a4 != nullptr && !parseLong(a4, tiles)) || (ffGiven && !parseFloat(a5, ff))) {
        Serial.println(
            F("# usage: a <mm/s> <r mm> <deg> [tiles] [ff|d] [mvwc], e.g. a 175 130 90 3 d m"));
        return;
    }
    if (v < 50.0f || v > ARC_SPEED_MAX_MM_S || r < 50.0f || r > 0.5f * g_fast.step.pitchMm ||
        deg == 0.0f || deg > 180.0f || deg < -180.0f || tiles < 1 || tiles > ARC_TILES_MAX ||
        (ffGiven && (ff < 0.0f || ff > 3.0f))) {
        Serial.println(F("# refused: 50 <= mm/s <= 400, 50 <= r <= half a tile, |deg| <= 180,"));
        Serial.println(F("#   1 <= tiles <= 6, 0 <= ff <= 3"));
        return;
    }
    arcBeginCmd(v, r, deg, static_cast<uint8_t>(tiles), ff, a6);
}

// rq [share]: the arcs' turn-rate ramp (KEPT_FAST_ARC_RAMP; 0 = the plain circle).
void cmdRamp(const char *a1)
{
    if (a1 != nullptr) {
        g_fast.step.arc.rampFrac = static_cast<float>(atof(a1));
    }
    Serial.print(F("ramp,"));
    Serial.println(g_fast.step.arc.rampFrac, 2);
}

// la [ms]: how far ahead the arcs' references are taken (KEPT_FAST_ARC_LEAD_MS).
void cmdLead(const char *a1)
{
    if (a1 != nullptr) {
        g_fast.step.arc.leadMs = static_cast<float>(atof(a1));
    }
    Serial.print(F("lead_ms,"));
    Serial.println(g_fast.step.arc.leadMs, 0);
}

} // namespace bench
