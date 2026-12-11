// ============================================================================
//  tools/bench/main.cpp  --  bench firmware: checks every sensor and motor on the robot and takes
//  the measurements the spec/ constants need. Not the mission. See README.md.
//
//  The motors NEVER move on their own: only `o`, `s`, `t` and `a` start them, and any byte received
//  while a command runs stops it. Limits that hold whatever the controller does: a duty cap, a time
//  cap, a distance cap, a front cut-off and a pushed-but-not-moving cut-off.
//
//  Everything above the drivers is the mission's own code: perceive() (sense/Perception.h), the
//  motion controller and moves (motion/MotionControl.h, motion/MotionPrimitives.h) with
//  missionParams(), and the IR calibration (sense/LineSense.h, line_cal_store.h). A number
//  measured here is the number the mission sees.
//
//  Output: lines starting with '#' are for people. Every other line is CSV whose first field names
//  its kind (status, stat, open, move, result, cal), so a saved log can be split with grep.
// ============================================================================

#include <Arduino.h>

#include "app/heading_estimator.h"
#include "bench.h"
#include "commands.h"
#include "core/Scheduler.h"
#include "hal/encoders.h"
#include "hal/line_sensors.h"
#include "hal/motors.h"
#include "hal/ultrasonic.h"
#include "sense/LineSense.h"
#include "spec/tuning/KeptRun.h"

namespace bench
{

MissionParams g_params = missionParams(); // the explore's moves: `s` and `t` by default
MissionParams keptParamsMake(bool fast)
{
    MissionParams p = missionParams();
    keptParamsSet(p, fast);
    return p;
}
MissionParams g_safe = keptParamsMake(false); // the safe run's: `s` and `t` after `use s`
MissionParams g_fast =
    keptParamsMake(true);         // the fast run's: `a` and `sf`, `s` and `t` after `use f`
MissionParams *g_sel = &g_params; // what `s`, `t` and `g` work on (`use`)
char g_selName = 'e';

RobotState g_state;
Perceiver g_pc;
PerceiveParams g_pp;
Perception g_per;
bool g_imuPresent = false;

int32_t g_encZeroL = 0; // the counts `z` called zero
int32_t g_encZeroR = 0;
uint32_t g_tickMaxUs = 0; // slowest tick since the last report

Activity g_act = Activity::Idle;
uint32_t g_actStartMs = 0;
uint32_t g_lastLogMs = 0;

bool g_calInUse = false; // the perceiver has a calibration
bool g_calFromCapture = false;

MotionControl g_mc;
Straight g_straight;
float g_moveDist0 = 0.0f;
float g_moveHeading0 = 0.0f;
int16_t g_dutyL = 0;
int16_t g_dutyR = 0;

// Stop whatever runs. The motors are off afterwards whatever was running.
void stopActivity(const __FlashStringHelper *why)
{
    switch (g_act) {
        case Activity::Open:
            openEnd(why);
            break;
        case Activity::Straight:
        case Activity::Turn:
            moveEnd(why);
            break;
        case Activity::Arc:
            arcEnd(why);
            break;
        case Activity::Measure:
            Serial.println(F("# measure stopped early"));
            measureFinish();
            break;
        case Activity::Capture:
            Serial.println(F("# capture abandoned - the calibration in use is unchanged"));
            break;
        case Activity::Check:
            Serial.println(F("# check stopped before it had read for long enough"));
            break;
        case Activity::Stream:
        case Activity::Idle:
            break;
    }
    motorsStop();
    g_act = Activity::Idle;
}

namespace
{

void activityTick()
{
    switch (g_act) {
        case Activity::Stream:
            streamTick();
            break;
        case Activity::Measure:
            measureStep();
            break;
        case Activity::Capture:
            captureStep();
            break;
        case Activity::Open:
            openTick();
            break;
        case Activity::Straight:
        case Activity::Turn:
            moveTick();
            break;
        case Activity::Check:
            checkTick();
            break;
        case Activity::Arc:
            arcTick();
            break;
        case Activity::Idle:
            break;
    }
}

} // namespace
} // namespace bench

using namespace bench;

void setup()
{
    Serial.begin(DEBUG_SERIAL_BAUD);
    motorsInit(); // EN stays low (coast) until a move command
    encodersInit();
    lineSensorsInit();
    Serial.println(F("# bench: zeroing the gyro - keep the robot still"));
    g_imuPresent = headingEstimatorInit();
    ultrasonicInit();

    perceiverReset(g_pc);
    loadStoredCalibration();
    Serial.println(F("# bench ready - motors off. h for help"));
}

void loop()
{
    static uint32_t nextTickMs = 0;
    const uint32_t nowMs = millis();
    pollSerial(nowMs);
    if (!tickDue(nowMs, nextTickMs, CONTROL_LOOP_PERIOD_MS)) {
        return;
    }
    const uint32_t t0 = micros();
    g_state.timestampMs = nowMs;
    readSensors();
    perceive(g_pc, g_state, g_pp, g_per);
    activityTick();
    const uint32_t us = micros() - t0;
    g_tickMaxUs = us > g_tickMaxUs ? us : g_tickMaxUs;
}
