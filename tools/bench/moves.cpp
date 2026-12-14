// ============================================================================
//  tools/bench/moves.cpp  --  `s`, `sf` and `t`: closed-loop straights and turns with the mission's
//  own controller, and the gains they use (`use`, `g`).
// ============================================================================

#include <string.h>

#include "bench.h"
#include "commands.h"
#include "spec/tuning/Motion.h"

namespace bench
{

namespace
{

Turn g_turn;
float g_moveArg = 0.0f;   // mm or deg, as asked
float g_moveSpeed = 0.0f; // `s` only
bool g_moveFast = false;  // `sf`: the fast run's plan and controller

} // namespace

void moveBegin(Activity kind, float arg, float speed, bool fast = false)
{
    g_moveFast = fast;
    g_moveArg = arg;
    g_moveSpeed = speed;
    g_moveDist0 = g_per.motion.distMm;
    g_moveHeading0 = g_per.motion.headingDeg;
    if (kind == Activity::Straight) {
        straightBegin(g_straight, g_per.motion, arg, speed, 0.0f, g_per.motion.headingDeg);
    } else {
        turnBegin(g_turn, g_per.motion, headingWrapDeg(g_per.motion.headingDeg + arg), arg);
    }
    g_act = kind;
    g_actStartMs = g_lastLogMs = g_state.timestampMs;
    Serial.println(F("# move,t_ms,ref,dist_mm,speed_mm_s,heading_deg,yaw_dps,dutyL,dutyR,usF"));
    Serial.println(F("# ref = the profile's mm (s) or deg turned (t)"));
    motorsStart();
}

void moveEnd(const __FlashStringHelper *why)
{
    motorsStop();
    const bool straight = g_act == Activity::Straight;
    g_act = Activity::Idle;
    const uint32_t ms = g_state.timestampMs - g_actStartMs;
    const float travelled = g_per.motion.distMm - g_moveDist0;
    const float turned = headingWrapDeg(g_per.motion.headingDeg - g_moveHeading0);
    // result,kind,asked,speed,ms,travelled_mm,turned_deg,error,why
    Serial.println(F("# result,kind,asked,speed_mm_s,ms,travelled_mm,turned_deg,error,why"));
    Serial.print(F("result,"));
    Serial.print(straight ? F("straight") : F("turn"));
    printCsvF(g_moveArg, 1);
    printCsvF(straight ? g_moveSpeed : 0.0f, 0);
    printCsv(static_cast<int32_t>(ms));
    printCsvF(travelled, 1);
    printCsvF(turned, 2);
    // A straight's error is in mm along the move; a turn's in deg against the target heading.
    printCsvF(straight ? g_moveArg - travelled
                       : headingWrapDeg(g_turn.targetHeadingDeg - g_per.motion.headingDeg),
              2);
    Serial.print(',');
    Serial.println(why);
}

void moveLog(float ref)
{
    if (g_state.timestampMs - g_lastLogMs < MOVE_LOG_MS) {
        return;
    }
    g_lastLogMs = g_state.timestampMs;
    Serial.print(F("move,"));
    Serial.print(g_state.timestampMs - g_actStartMs);
    printCsvF(ref, 1);
    printCsvF(g_per.motion.distMm - g_moveDist0, 1);
    printCsvF(g_per.motion.speedMmS, 0);
    printCsvF(g_per.motion.headingDeg, 2);
    printCsvF(g_per.motion.yawRateDps, 1);
    printCsv(g_dutyL);
    printCsv(g_dutyR);
    printCsv(usValid(RobotState::kUsFront) ? g_state.distFrontMm : 0);
    Serial.println();
}

void moveTick()
{
    const bool straight = g_act == Activity::Straight;
    MotionTarget target;
    MoveStatus st;
    if (straight) {
        st = straightStep(g_straight, g_moveFast ? g_fast.step.plan : g_sel->step.plan,
                          g_per.motion, 0.0f, CONTROL_LOOP_PERIOD_MS, target);
    } else {
        st = turnStep(g_turn, g_sel->step.plan, g_per.motion, CONTROL_LOOP_PERIOD_MS, target);
    }
    const MotionOutput out = motionControlStep(g_mc, g_moveFast ? g_fast.control : g_sel->control,
                                               target, g_per.motion, CONTROL_LOOP_PERIOD_MS);
    drive(out.left, out.right);
    moveLog(straight ? g_straight.refMm - g_moveDist0 : g_turn.refAngleDeg);

    const uint32_t ms = g_state.timestampMs - g_actStartMs;
    const float travelled = g_per.motion.distMm - g_moveDist0;
    if (st == MoveStatus::Done) {
        moveEnd(F("done"));
    } else if (st == MoveStatus::Stuck) {
        moveEnd(F("STUCK: no progress"));
    } else if (g_mc.stalled) {
        moveEnd(F("STALLED: pushing, not moving"));
    } else if (ms >= MOVE_MAX_MS) {
        moveEnd(F("TIME CAP"));
    } else if (travelled > DIST_CAP_MM + 50.0f || travelled < -(DIST_CAP_MM + 50.0f)) {
        moveEnd(F("DISTANCE CAP"));
    } else if (straight && g_moveArg > 0.0f && usValid(RobotState::kUsFront) &&
               g_state.distFrontMm <= FRONT_CUT_MM && g_per.motion.speedMmS > FRONT_CUT_MIN_MM_S) {
        moveEnd(F("FRONT CUT: wall ahead"));
    }
}

void cmdStraight(char *a1, char *a2, bool fast)
{
    float mm = 0.0f;
    float v = SEARCH_SPEED_MM_S;
    if (!parseFloat(a1, mm) || mm == 0.0f || (a2 != nullptr && !parseFloat(a2, v)) || v <= 0.0f) {
        Serial.println(F("# usage: s <mm> [mm/s], e.g. s 500 or s -250 100"));
        return;
    }
    if (mm > DIST_CAP_MM || mm < -DIST_CAP_MM || v > SPEED_CAP_MM_S) {
        Serial.println(F("# refused: |mm| <= 2100 and mm/s <= 600"));
        return;
    }
    moveBegin(Activity::Straight, mm, v, fast);
}

void cmdTurn(char *a1)
{
    float deg = 0.0f;
    if (!parseFloat(a1, deg) || deg == 0.0f) {
        Serial.println(F("# usage: t <deg>, CCW positive, e.g. t 90 or t -180"));
        return;
    }
    if (deg > TURN_CAP_DEG || deg < -TURN_CAP_DEG) {
        Serial.println(F("# refused: |deg| <= 360"));
        return;
    }
    moveBegin(Activity::Turn, deg, 0.0f);
}

// `use`: which run's plan and gains `s`, `t` and `g` work on.
void cmdUse(const char *a1)
{
    if (a1 != nullptr && strcmp(a1, "e") == 0) {
        g_sel = &g_params;
    } else if (a1 != nullptr && strcmp(a1, "s") == 0) {
        g_sel = &g_safe;
    } else if (a1 != nullptr && strcmp(a1, "f") == 0) {
        g_sel = &g_fast;
    } else {
        Serial.println(F("# usage: use e|s|f (explore, safe run, fast run)"));
        return;
    }
    g_selName = a1[0];
    Serial.print(F("# s and t now use the "));
    Serial.println(g_selName == 'e' ? F("explore's")
                                    : (g_selName == 's' ? F("safe run's") : F("fast run's")));
}

void printGains()
{
    const MotionControlParams &c = g_sel->control;
    Serial.print(F("gains,"));
    Serial.print(g_selName);
    Serial.print(F(",kpTurn,"));
    Serial.print(c.kpTurn, 2);
    Serial.print(F(",kdTurn,"));
    Serial.print(c.kdTurn, 2);
    Serial.print(F(",kiHold,"));
    Serial.print(c.kiHold, 2);
    Serial.print(F(",kpDist,"));
    Serial.print(c.kpDist, 2);
    Serial.print(F(",kiDist,"));
    Serial.println(c.kiDist, 2);
}

// `g kpT kdT kiH [kpD kiD]`: set the gains of the set in use, until reset. No numbers: print them.
void cmdGains(const char *a1, const char *a2, const char *a3, const char *a4, const char *a5)
{
    if (a1 == nullptr) {
        printGains();
        return;
    }
    float kpT = 0.0f;
    float kdT = 0.0f;
    float kiH = 0.0f;
    float kpD = g_sel->control.kpDist;
    float kiD = g_sel->control.kiDist;
    const bool ok = parseFloat(a1, kpT) && a2 != nullptr && parseFloat(a2, kdT) && a3 != nullptr &&
                    parseFloat(a3, kiH) && (a4 == nullptr || parseFloat(a4, kpD)) &&
                    (a5 == nullptr || parseFloat(a5, kiD));
    if (!ok || kpT < 0.0f || kpT > 40.0f || kdT < 0.0f || kdT > 10.0f || kiH < 0.0f ||
        kiH > 100.0f || kpD < 0.0f || kpD > 40.0f || kiD < 0.0f || kiD > 40.0f) {
        Serial.println(F("# usage: g kpTurn kdTurn kiHold [kpDist kiDist], e.g. g 8 1 8"));
        Serial.println(F("#   0 <= kpTurn, kpDist, kiDist <= 40, kdTurn <= 10, kiHold <= 100"));
        return;
    }
    MotionControlParams &c = g_sel->control;
    c.kpTurn = kpT;
    c.kdTurn = kdT;
    c.kiHold = kiH;
    c.kpDist = kpD;
    c.kiDist = kiD;
    printGains();
}

} // namespace bench
