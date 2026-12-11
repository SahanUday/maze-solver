// ============================================================================
//  tools/bench/measure.cpp  --  `m`: hold still and measure the mean, spread and range of every
//  sensor.
// ============================================================================

#include <math.h>
#include <string.h>

#include "bench.h"
#include "commands.h"
#include "spec/tuning/Motion.h"

namespace bench
{

namespace
{

constexpr uint16_t MEASURE_DEFAULT_MS = 2000;
constexpr uint16_t MEASURE_MAX_MS = 60000;
constexpr uint8_t LABEL_MAX = 16;

// `m`: Welford running mean and spread per quantity.
struct Stat {
    uint16_t n;
    float mean;
    float m2;
    int32_t lo;
    int32_t hi;
};
enum StatIndex : uint8_t {
    STAT_IR0 = 0, // ..STAT_IR0 + 7
    STAT_US_F = IR_CHANNEL_COUNT,
    STAT_US_L,
    STAT_US_R,
    STAT_ACC_FWD,
    STAT_INCLINE,
    STAT_GYRO_YAW,
    STAT_COUNT
};
Stat g_stat[STAT_COUNT];
uint16_t g_measureMs = MEASURE_DEFAULT_MS;
uint16_t g_measureTicks = 0;
float g_measureHeading0 = 0.0f;
char g_label[LABEL_MAX + 1];

void statReset(Stat &s)
{
    s.n = 0;
    s.mean = 0.0f;
    s.m2 = 0.0f;
    s.lo = INT32_MAX;
    s.hi = INT32_MIN;
}

void statAdd(Stat &s, int32_t v)
{
    if (s.n == UINT16_MAX) {
        return;
    }
    ++s.n;
    const float x = static_cast<float>(v);
    const float delta = x - s.mean;
    s.mean += delta / static_cast<float>(s.n);
    s.m2 += delta * (x - s.mean);
    s.lo = v < s.lo ? v : s.lo;
    s.hi = v > s.hi ? v : s.hi;
}

} // namespace

void measureBegin(uint16_t ms, const char *label)
{
    for (uint8_t i = 0; i < STAT_COUNT; ++i) {
        statReset(g_stat[i]);
    }
    g_measureMs = ms;
    g_measureTicks = 0;
    g_measureHeading0 = g_per.motion.headingDeg;
    strncpy(g_label, label != nullptr ? label : "-", LABEL_MAX);
    g_label[LABEL_MAX] = '\0';
    g_act = Activity::Measure;
    g_actStartMs = g_state.timestampMs;
    Serial.print(F("# measuring "));
    Serial.print(g_label);
    Serial.print(F(" for "));
    Serial.print(ms);
    Serial.println(F(" ms - keep still"));
}

void measureTick()
{
    ++g_measureTicks;
    for (uint8_t ch = 0; ch < IR_CHANNEL_COUNT; ++ch) {
        statAdd(g_stat[STAT_IR0 + ch], g_state.irRaw[ch]);
    }
    // Every tick that holds an echo. A sensor refreshes every 60 ms, so each reading is counted
    // about six times; that leaves the mean and sd as they are. (Counting only changed values
    // would drop a reading that is steady to the millimetre: a real target, not a dead sensor.)
    const uint16_t us[3] = {g_state.distFrontMm, g_state.distLeftMm, g_state.distRightMm};
    for (uint8_t i = 0; i < 3; ++i) {
        if (usValid(static_cast<uint8_t>(1u << i))) {
            statAdd(g_stat[STAT_US_F + i], us[i]);
        }
    }
    statAdd(g_stat[STAT_ACC_FWD], g_state.imu.accel[IMU_ACCEL_AXIS_FORWARD]);
    statAdd(g_stat[STAT_INCLINE], g_per.inclineCounts);
    statAdd(g_stat[STAT_GYRO_YAW], g_state.imu.gyro[IMU_GYRO_AXIS_YAW]);
}

void printStat(const __FlashStringHelper *name, const Stat &s)
{
    Serial.print(F("stat,"));
    Serial.print(g_label);
    Serial.print(',');
    Serial.print(name);
    printCsv(s.n);
    if (s.n == 0) {
        Serial.println(F(",,,,"));
        return;
    }
    printCsvF(s.mean, 1);
    printCsvF(sqrtf(s.m2 / static_cast<float>(s.n)), 2);
    printCsv(s.lo);
    printCsv(s.hi);
    Serial.println();
}

void measureFinish()
{
    static const char irNames[IR_CHANNEL_COUNT][4] PROGMEM = {"ir0", "ir1", "ir2", "ir3",
                                                              "ir4", "ir5", "ir6", "ir7"};
    Serial.println(F("# stat,label,name,n,mean,sd,min,max"));
    for (uint8_t ch = 0; ch < IR_CHANNEL_COUNT; ++ch) {
        printStat(reinterpret_cast<const __FlashStringHelper *>(irNames[ch]),
                  g_stat[STAT_IR0 + ch]);
    }
    printStat(F("usF"), g_stat[STAT_US_F]);
    printStat(F("usL"), g_stat[STAT_US_L]);
    printStat(F("usR"), g_stat[STAT_US_R]);
    printStat(F("accFwd"), g_stat[STAT_ACC_FWD]);
    printStat(F("incline"), g_stat[STAT_INCLINE]);
    printStat(F("gyroYaw"), g_stat[STAT_GYRO_YAW]);
    const float drift = headingWrapDeg(g_per.motion.headingDeg - g_measureHeading0);
    // Divide by the time that really passed: a key can end the run before g_measureMs.
    uint32_t elapsedMs = g_state.timestampMs - g_actStartMs;
    elapsedMs = elapsedMs == 0 ? 1 : elapsedMs;
    Serial.print(F("# "));
    Serial.print(g_measureTicks);
    Serial.print(F(" ticks; us n = ticks with an echo, 0 = none heard; heading moved "));
    Serial.print(drift, 2);
    Serial.print(F(" deg = "));
    Serial.print(drift * 60000.0f / static_cast<float>(elapsedMs), 2);
    Serial.println(F(" deg/min"));
}

// The `m` tick: add this tick, and finish when its time is up.
void measureStep()
{
    measureTick();
    if (g_state.timestampMs - g_actStartMs >= g_measureMs) {
        g_act = Activity::Idle;
        measureFinish();
    }
}

void cmdMeasure(char *a1, char *a2)
{
    long ms = MEASURE_DEFAULT_MS;
    const char *label = a1;
    if (parseLong(a1, ms)) {
        label = a2;
    } else {
        ms = MEASURE_DEFAULT_MS;
    }
    if (ms < 100 || ms > MEASURE_MAX_MS) {
        Serial.println(F("# usage: m [ms 100..60000] [label], e.g. m 3000 white_board"));
        return;
    }
    measureBegin(static_cast<uint16_t>(ms), label);
}

} // namespace bench
