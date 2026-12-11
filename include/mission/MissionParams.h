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
#include "motion/LineProfile.h"
#include "motion/MotionControl.h"
#include "motion/MotionPrimitives.h"
#include "spec/fixed/Hardware.h"
#include "spec/tuning/CellExplorer.h"
#include "spec/tuning/FloorPattern.h"
#include "spec/tuning/Imu.h"
#include "spec/tuning/KeptRun.h"
#include "spec/tuning/LineFollow.h"
#include "spec/tuning/Motion.h"

// A run on the maps kept from the exploring trial (ADR 0038): from the start tile to the finish by
// the quickest route over them, nothing explored. KeptRun.h loads the maps.
enum class KeptMode : uint8_t {
    Off,
    // Verifies as it goes: the walls read on the start tile and on the entry tile must agree with
    // the kept map, and a wall found where the map has none is written to it, which changes the
    // route (the corrected map is saved for the fast run, RunSave.h). With no way left on the map
    // it looks for one.
    Safe,
    // Trusts the map: no wall read on the way is written to it.
    Fast,
};

struct MissionParams : CellExplorerParams, MarkerExitParams {
    PartRange parts; // which parts to run: the whole course by default
    KeptMode kept = KeptMode::Off;
    // The fast run takes the last corner before Section B's finish as an arc (it needs arcs on).
    bool arcIntoFinish = false;
    // ... and the last corner before Section A's marker tile (the way out).
    bool arcIntoMarker = false;
    // ... and rolls on over marker B into Section B when its route goes straight on.
    bool rollIntoB = false;
    // ... and rolls off the marker's tile without stopping when it arrives facing the way out.
    bool rollOffMarker = false;
    FinishSource finish; // what tells Section B's exploring the finish is reached
    // AProve and AExit's way back never enter the start tile (rules p.5: a re-entry before the
    // finish aborts the attempt), so a look that lies only behind it is not made and the path may
    // end unproved.
    bool proveKeepsOutOfStart = SECTION_A_PROVE_KEEPS_OUT_OF_START;
    MotionControlParams control;     // every move but the line's
    MotionControlParams lineControl; // the line, and from its end onto Section B's entry tile
    LineParams line;
    LineProfileUse lineUse;  // slowing for the bends the explore recorded (the fast run)
    BridgeEntryParams entry; // from the line's end onto Section B's entry tile
};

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
    p.lineControl = c;

    p.pattern.frameMinMm = MARKER_FRAME_MIN_MM;
    p.pattern.frameMaxMm = MARKER_FRAME_MAX_MM;
    p.pattern.farFrameMinMm = MARKER_FAR_FRAME_MIN_MM;
    p.pattern.centreMinMm = MARKER_CENTRE_MIN_MM;
    p.pattern.centreMaxMm = MARKER_CENTRE_MAX_MM;
    p.pattern.gapMinMm = GAP_MIN_MM;
    p.pattern.glitchMm = FLOOR_GLITCH_MM;
    p.finish = finishOnWhiteSource();

    LineParams &l = p.line;
    l.kp = KP_LINE;
    l.kd = KD_LINE;
    l.steerMaxDeg = LINE_STEER_MAX_DEG;
    l.speedMmS = LINE_SPEED_MM_S;
    l.accelMmS2 = LINE_ACCEL_MM_S2;
    l.slowdownErrMm = LINE_SLOWDOWN_ERR_MM;
    l.slowdownPct = LINE_SLOWDOWN_PCT;
    l.slowdownFromMm = LINE_SLOWDOWN_FROM_MM;
    l.cornerErrMm = LINE_CORNER_ERR_MM;
    l.searchRateDps = LINE_SEARCH_RATE_DPS;
    l.searchSpeedMmS = LINE_SEARCH_SPEED_MM_S;
    l.lostTimeoutMs = LINE_LOST_TIMEOUT_MS;
    l.endLostMm = LINE_END_LOST_MM;
    l.holdSpeed = LINE_HOLD_SPEED;
    l.holdLagMm = LINE_HOLD_LAG_MM;
    l.stuckSpeedMmS = LINE_STUCK_SPEED_MM_S;
    l.stuckMs = LINE_STUCK_MS;
    l.boostMaxDuty = LINE_BOOST_MAX_DUTY;
    l.boostDutyPerS = LINE_BOOST_DUTY_PER_S;
    l.rampInclineCounts = RAMP_INCLINE_COUNTS;
    l.floorBlackMm = LINE_FLOOR_BLACK_MM;
    l.floorLongMm = LINE_FLOOR_LONG_MM;
    l.floorGlitchMm = FLOOR_GLITCH_MM;

    BridgeEntryParams &e = p.entry;
    e.speedMmS = ENTRY_SPEED_MM_S;
    e.markerWithinMm = ENTRY_MARKER_WITHIN_MM;
    e.frontStopMm = ENTRY_FRONT_STOP_MM;
    e.wallKp = ENTRY_WALL_KP;
    e.steerMaxDeg = ENTRY_STEER_MAX_DEG;
    e.wallsToCentreMm = ENTRY_WALLS_TO_CENTRE_MM;
    e.wallsLagS = ENTRY_WALLS_LAG_S;
    e.wallsArmMm = ENTRY_WALLS_ARM_MM;
    return p;
}

// Lengthen the wall sampling lead towards the braking distance, up to the run's limit.
inline void keptLeadFit(MissionParams &p)
{
    const float brakeMm = p.step.cruiseMmS * p.step.cruiseMmS / (2.0f * planDecel(p.step.plan));
    if (p.step.sampleLeadMm < brakeMm) {
        const float limit =
            p.kept == KeptMode::Fast ? KEPT_FAST_SAMPLE_LEAD_MAX_MM : KEPT_SAMPLE_LEAD_MAX_MM;
        const float lead = brakeMm + 2.0f;
        p.step.sampleLeadMm = lead < limit ? lead : limit;
    }
}

// The parameters of a run on the kept maps, from the way out of Section A to the finish tile.
inline void keptParamsSet(MissionParams &p, bool fast)
{
    p.kept = fast ? KeptMode::Fast : KeptMode::Safe;
    p.parts = PartRange{KEPT_RUN_PART_FIRST, Part::BExplore};
    p.step.cruiseMmS = fast ? KEPT_FAST_SPEED_MM_S : KEPT_SAFE_SPEED_MM_S;
    p.step.plan.accelMmS2 = fast ? KEPT_FAST_ACCEL_MM_S2 : KEPT_SAFE_ACCEL_MM_S2;
    p.step.plan.decelMmS2 = fast ? KEPT_FAST_DECEL_MM_S2 : 0.0f;
    p.step.plan.turnRateMaxDps = fast ? KEPT_FAST_TURN_RATE_DPS : KEPT_SAFE_TURN_RATE_DPS;
    p.step.wall.kp = KEPT_WALL_KP;
    p.step.arc.on = fast && KEPT_FAST_ARCS;
    p.step.arc.speedMmS = KEPT_FAST_ARC_SPEED_MM_S;
    p.step.arc.radiusMm = KEPT_FAST_ARC_RADIUS_MM;
    p.step.arc.chainMax = KEPT_FAST_ARC_CHAIN_MAX;
    p.step.arc.rampFrac = KEPT_FAST_ARC_RAMP;
    p.step.arc.entryLateMm = KEPT_FAST_ARC_ENTRY_LATE_MM;
    p.step.arc.leadMs = KEPT_FAST_ARC_LEAD_MS;
    p.step.arc.restLegCapMm = KEPT_FAST_ARC_REST_LEG_CAP_MM;
    p.step.arc.restLegSpeedMmS = KEPT_FAST_ARC_REST_LEG_SPEED_MM_S;
    p.step.arc.chainSpeedMmS = KEPT_FAST_ARC_CHAIN_SPEED_MM_S;
    p.step.arc.chainEntryLateMm = KEPT_FAST_ARC_CHAIN_LATE_MM;
    // Each run's own gains (KeptRun.h); the line keeps lineControl.
    p.control.kpTurn = fast ? KEPT_FAST_KP_TURN : KEPT_SAFE_KP_TURN;
    p.control.kdTurn = fast ? KEPT_FAST_KD_TURN : KEPT_SAFE_KD_TURN;
    p.control.kiHold = fast ? KEPT_FAST_KI_TURN_HOLD : KEPT_SAFE_KI_TURN_HOLD;
    p.control.kpDist = fast ? KEPT_FAST_KP_DISTANCE : KEPT_SAFE_KP_DISTANCE;
    p.control.kiDist = fast ? KEPT_FAST_KI_DISTANCE : KEPT_SAFE_KI_DISTANCE;
    if (fast) {
        p.step.plan.turnAccelDps2 = KEPT_FAST_TURN_ACCEL_DPS2;
        // The maze moves drive on the wheels as measured; the line keeps lineControl.
        p.control.ffPwmPerMmS = KEPT_FAST_FF_PWM_PER_MM_S;
        p.control.ffPwmFriction = KEPT_FAST_FF_FRICTION_DUTY;
        p.control.ffScaleR = KEPT_FAST_FF_RIGHT_SCALE;
        if (KEPT_FAST_LINE_MEASURED_FF) { // the line's speeds then are the robot's own
            p.lineControl.ffPwmPerMmS = KEPT_FAST_FF_PWM_PER_MM_S;
            p.lineControl.ffPwmFriction = KEPT_FAST_FF_FRICTION_DUTY;
            p.lineControl.ffScaleR = KEPT_FAST_FF_RIGHT_SCALE;
        }
        p.control.ffPwmPerDpsRolling = KEPT_FAST_FF_PWM_PER_DPS_ROLLING;
        p.approachSpeedMmS = KEPT_FAST_APPROACH_SPEED_MM_S;
        p.arcIntoFinish = KEPT_FAST_ARC_INTO_FINISH;
        p.arcIntoMarker = KEPT_FAST_ARC_INTO_MARKER;
        p.rollOffMarker = KEPT_FAST_ROLL_OFF_MARKER;
        p.rollIntoB = KEPT_FAST_ROLL_INTO_B;
        // The line: the safe run keeps the explore's settings; the fast run has its own to raise.
        p.line.holdSpeed = KEPT_FAST_LINE_HOLD_SPEED;
        p.line.speedMmS = KEPT_FAST_LINE_SPEED_MM_S;
        p.line.slowdownPct = KEPT_FAST_LINE_SLOWDOWN_PCT;
        p.line.slowdownErrMm = KEPT_FAST_LINE_SLOWDOWN_ERR_MM;
        p.line.accelMmS2 = KEPT_FAST_LINE_ACCEL_MM_S2;
        p.line.searchRateDps = KEPT_FAST_LINE_SEARCH_RATE_DPS;
        p.lineUse.turnDps = KEPT_FAST_LINE_TURN_DPS;
        p.lineUse.minMmS = KEPT_FAST_LINE_BEND_MIN_MM_S;
        p.lineUse.decelMmS2 = KEPT_FAST_LINE_BEND_DECEL_MM_S2;
        p.lineUse.aheadMm = KEPT_FAST_LINE_BEND_AHEAD_MM;
        p.lineUse.earlyMm = KEPT_FAST_LINE_BEND_EARLY_MM;
        p.lineUse.straightMmS = KEPT_FAST_LINE_STRAIGHT_MM_S;
        p.lineUse.steerLeadMm = KEPT_FAST_LINE_STEER_LEAD_MM;
        p.lineUse.steerMaxDeg = KEPT_FAST_LINE_STEER_MAX_DEG;
        p.lineUse.tightDeg = KEPT_FAST_LINE_CORNER_DEG;
        p.lineUse.planDeg = KEPT_FAST_LINE_PLAN_DEG;
        p.lineUse.planMaxDeg = KEPT_FAST_LINE_PLAN_MAX_DEG;
        p.lineUse.planRadiusMm = KEPT_FAST_LINE_PLAN_RADIUS_MM;
        p.lineUse.planSpeedMmS = KEPT_FAST_LINE_PLAN_SPEED_MM_S;
        p.lineUse.planBeforeMm = KEPT_FAST_LINE_PLAN_BEFORE_MM;
        p.lineUse.planAfterMm = KEPT_FAST_LINE_PLAN_AFTER_MM;
        p.lineUse.planTriggerErrMm = KEPT_FAST_LINE_PLAN_TRIGGER_ERR_MM;
        p.lineUse.planBrakeMm = KEPT_FAST_LINE_PLAN_BRAKE_MM;
        p.lineUse.planRampFrac = KEPT_FAST_LINE_PLAN_RAMP;
        p.lineControl.ffPwmPerDpsRolling = KEPT_FAST_FF_PWM_PER_DPS_ROLLING;
        p.entry.speedMmS = KEPT_FAST_ENTRY_SPEED_MM_S;
    }
    keptLeadFit(p);
}
