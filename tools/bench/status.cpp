// ============================================================================
//  tools/bench/status.cpp  --  `w` and `v`: read every sensor and print it on one line.
// ============================================================================

#include "bench.h"
#include "commands.h"
#include "app/heading_estimator.h"
#include "core/Scheduler.h"
#include "hal/encoders.h"
#include "hal/line_sensors.h"
#include "hal/ultrasonic.h"

namespace bench
{

namespace
{

constexpr uint16_t STREAM_DEFAULT_MS = 100;
uint16_t g_streamMs = STREAM_DEFAULT_MS; // `v`

} // namespace

// The same driver calls as main.cpp's readSensors().
void readSensors()
{
    encodersRead(g_state.encoderCountL, g_state.encoderCountR);
    lineSensorsRead(g_state.irRaw);
    headingEstimatorRead(g_state);
    ultrasonicUpdate();
    g_state.distFrontMm = ultrasonicDistanceMm(Ultrasonic::Front);
    g_state.distLeftMm = ultrasonicDistanceMm(Ultrasonic::Left);
    g_state.distRightMm = ultrasonicDistanceMm(Ultrasonic::Right);
    g_state.usValid = ultrasonicValidMask();
}

void printStatusHeader()
{
    Serial.println(F("# status,t_ms,encL,encR,dist_mm,speed_mm_s,heading_deg,yaw_dps,ax,ay,az,gz,"
                     "incline,usF,usL,usR,ir0,ir1,ir2,ir3,ir4,ir5,ir6,ir7,floor,lineErr_mm"));
    Serial.println(F("# us 0 = no echo. floor 0 black 1 white 2 air 3 mixed, empty without a "
                     "calibration. encoders since z"));
}

void printStatus()
{
    Serial.print(F("status,"));
    Serial.print(g_state.timestampMs);
    printCsv(encL());
    printCsv(encR());
    printCsvF(g_per.motion.distMm, 1);
    printCsvF(g_per.motion.speedMmS, 1);
    printCsvF(g_per.motion.headingDeg, 2);
    printCsvF(g_per.motion.yawRateDps, 2);
    for (uint8_t i = 0; i < 3; ++i) {
        printCsv(g_state.imu.accel[i]);
    }
    printCsv(g_state.imu.gyro[IMU_GYRO_AXIS_YAW]);
    printCsv(g_per.inclineCounts);
    printCsv(usValid(RobotState::kUsFront) ? g_state.distFrontMm : 0);
    printCsv(usValid(RobotState::kUsLeft) ? g_state.distLeftMm : 0);
    printCsv(usValid(RobotState::kUsRight) ? g_state.distRightMm : 0);
    for (uint8_t ch = 0; ch < IR_CHANNEL_COUNT; ++ch) {
        printCsv(g_state.irRaw[ch]);
    }
    Serial.print(',');
    if (g_calInUse) {
        Serial.print(static_cast<uint8_t>(g_per.floor));
    }
    Serial.print(',');
    if (g_calInUse) {
        Serial.print(g_per.line.errMm, 1);
    }
    Serial.println();
}

void cmdStream(char *a1)
{
    long ms = STREAM_DEFAULT_MS;
    if (a1 != nullptr && !parseLong(a1, ms)) {
        Serial.println(F("# usage: v [ms], e.g. v 10"));
        return;
    }
    g_streamMs = static_cast<uint16_t>(ms < CONTROL_LOOP_PERIOD_MS ? CONTROL_LOOP_PERIOD_MS
                                                                   : (ms > 60000 ? 60000 : ms));
    printStatusHeader();
    g_act = Activity::Stream;
    g_lastLogMs = 0;
}

void streamTick()
{
    if (g_state.timestampMs - g_lastLogMs >= g_streamMs) {
        g_lastLogMs = g_state.timestampMs;
        printStatus();
    }
}

} // namespace bench
