// ============================================================================
// tools/bench/main.cpp  --  bench firmware: checks the sensors and motors and takes the
// measurements for spec/. Not the mission. See README.md.
//
// Motors move only on `o`, `s`, `t` and `a`; any byte stops them, and duty, time, distance,
// front and stall limits hold whatever the controller does. Perception, motion and calibration
// are the mission's own code. Lines starting '#' are for people, the rest is CSV.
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

bool g_calFromCapture = false; // the calibration in use is a capture, not the built one

MotionControl g_mc;
Straight g_straight;
float g_moveDist0 = 0.0f;
float g_moveHeading0 = 0.0f;
int16_t g_dutyL = 0;
int16_t g_dutyR = 0;

// The motors are off afterwards.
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
    if (!g_imuPresent) {
        Serial.println(F("# imu: MPU-6050 did not answer - no heading"));
    }
    ultrasonicInit();

    perceiverReset(g_pc);
    useBuiltCalibration();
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
