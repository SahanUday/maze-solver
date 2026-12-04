// ============================================================================
//  mission/MissionParams.h  --  what the mission manager runs with. Pure logic, no hardware.
//  docs/architecture/modules/mission_manager.md
// ============================================================================

#pragma once

#include "mission/BridgeEntry.h"
#include "mission/CellExplorer.h"
#include "mission/FinishSource.h"
#include "mission/MarkerExit.h"
#include "mission/Parts.h"
#include "motion/LineFollow.h"
#include "motion/MotionControl.h"
#include "motion/MotionPrimitives.h"
#include "spec/fixed/Hardware.h"
#include "spec/tuning/CellExplorer.h"
#include "spec/tuning/FloorPattern.h"
#include "spec/tuning/Imu.h"
#include "spec/tuning/LineFollow.h"
#include "spec/tuning/Motion.h"

struct MissionParams : CellExplorerParams, MarkerExitParams {
    PartRange parts;     // which parts to run: the whole course by default
    FinishSource finish; // what tells Section B's exploring the finish is reached
    // AProve and AExit's way back never enter the start tile (rules p.5: a re-entry before the
    // finish aborts the attempt), so a look that lies only behind it is not made and the path may
    // end unproved.
    bool proveKeepsOutOfStart = SECTION_A_PROVE_KEEPS_OUT_OF_START;
    MotionControlParams control;
    LineParams line;
    BridgeEntryParams entry; // from the line's end onto Section B's entry tile
};

// A marker's detection windows (spec/tuning/FloorPattern.h); the gap and the glitch are shared.
inline PatternParams markerPattern(float frameMinMm, float frameMaxMm, float farFrameMinMm,
                                   float centreMinMm, float centreMaxMm)
{
    PatternParams pp;
    pp.frameMinMm = frameMinMm;
    pp.frameMaxMm = frameMaxMm;
    pp.farFrameMinMm = farFrameMinMm;
    pp.centreMinMm = centreMinMm;
    pp.centreMaxMm = centreMaxMm;
    pp.gapMinMm = GAP_MIN_MM;
    pp.glitchMm = FLOOR_GLITCH_MM;
    return pp;
}

// Every parameter at its spec/ value: what the robot runs with.
inline MissionParams missionParams()
{
    MissionParams p;
    PlanParams &plan = p.step.plan;
    plan.accelMmS2 = ACCEL_MM_S2;
    plan.turnRateMaxDps = TURN_RATE_MAX_DPS;
    plan.turnAccelDps2 = TURN_ACCEL_DPS2;
    plan.stepToleranceMm = STEP_TOLERANCE_MM;
    plan.turnToleranceDeg = TURN_TOLERANCE_DEG;
    plan.turnSettleMs = TURN_SETTLE_MS;
    plan.progressMinMm = PROGRESS_MIN_MM;
    plan.progressMinDeg = PROGRESS_MIN_DEG;
    plan.patienceMs = PATIENCE_MS;

    MotionControlParams &c = p.control;
    c.kpDist = KP_DISTANCE;
    c.kiDist = KI_DISTANCE;
    c.kdDist = KD_DISTANCE;
    c.kpTurn = KP_TURN;
    c.kiTurn = KI_TURN;
    c.kdTurn = KD_TURN;
    c.kiHold = KI_TURN_HOLD;
    c.ffScaleR = FEEDFORWARD_RIGHT_SCALE;
    c.ffPwmPerMmS = FEEDFORWARD_PWM_PER_MM_S;
    c.ffPwmPerDps = FEEDFORWARD_PWM_PER_DPS;
    c.ffPwmFriction = FEEDFORWARD_FRICTION_DUTY;
    c.minPwmL = CONTROL_MIN_PWM_L;
    c.minPwmR = CONTROL_MIN_PWM_R;
    c.pwmTop = MOTOR_PWM_TOP;
    c.stallDuty = STALL_DUTY;
    c.stallTimeMs = STALL_TIME_MS;
    c.stallMinSpeedMmS = STALL_MIN_SPEED_MM_S;
    c.stallMinYawDps = STALL_MIN_YAW_DPS;

    p.pattern =
        markerPattern(MARKER_A_FRAME_MIN_MM, MARKER_A_FRAME_MAX_MM, MARKER_A_FAR_FRAME_MIN_MM,
                      MARKER_A_CENTRE_MIN_MM, MARKER_A_CENTRE_MAX_MM);
    p.finish = finishOnWhiteSource();

    LineParams &l = p.line;
    l.kp = KP_LINE;
    l.kd = KD_LINE;
    l.steerMaxDeg = LINE_STEER_MAX_DEG;
    l.speedMmS = LINE_SPEED_MM_S;
    l.accelMmS2 = LINE_ACCEL_MM_S2;
    l.slowdownErrMm = LINE_SLOWDOWN_ERR_MM;
    l.slowdownPct = LINE_SLOWDOWN_PCT;
    l.searchRateDps = LINE_SEARCH_RATE_DPS;
    l.searchSpeedMmS = LINE_SEARCH_SPEED_MM_S;
    l.lostTimeoutMs = LINE_LOST_TIMEOUT_MS;
    l.endLostMm = LINE_END_LOST_MM;
    l.rampInclineCounts = RAMP_INCLINE_COUNTS;
    l.floorBlackMm = LINE_FLOOR_BLACK_MM;
    l.floorLongMm = LINE_FLOOR_LONG_MM;
    l.floorGlitchMm = FLOOR_GLITCH_MM;

    BridgeEntryParams &e = p.entry;
    e.speedMmS = ENTRY_SPEED_MM_S;
    e.boardToCentreMm = BRIDGE_IN_BOARD_TO_CENTRE_MM;
    e.markerTrustMm = ENTRY_MARKER_TRUST_MM;
    e.marker =
        markerPattern(MARKER_B_FRAME_MIN_MM, MARKER_B_FRAME_MAX_MM, MARKER_B_FAR_FRAME_MIN_MM,
                      MARKER_B_CENTRE_MIN_MM, MARKER_B_CENTRE_MAX_MM);
    return p;
}
