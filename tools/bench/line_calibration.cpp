// ============================================================================
// tools/bench/line_calibration.cpp  --  `k`, `f`, `cal`: the line sensor calibration.
// ============================================================================

#include "bench.h"
#include "commands.h"
#include "sense/LineSense.h"

namespace bench
{

namespace
{

constexpr uint16_t CAPTURE_LOG_MS = 500;

LineCalibration g_capture;

void printCalibration(const LineCalibration &cal)
{
    Serial.println(F("# cal,ch,white,black,range,usable"));
    for (uint8_t ch = 0; ch < IR_CHANNEL_COUNT; ++ch) {
        Serial.print(F("cal,"));
        Serial.print(ch);
        printCsv(cal.white[ch]);
        printCsv(cal.black[ch]);
        printCsv(cal.black[ch] > cal.white[ch] ? cal.black[ch] - cal.white[ch] : 0);
        printCsv(cal.scale[ch] != 0 ? 1 : 0);
        Serial.println();
    }
    Serial.print(F("# looks real (whites >= "));
    Serial.print(IR_CAL_WHITE_MIN_COUNTS);
    Serial.print(F(", spread >= "));
    Serial.print(IR_CAL_WHITE_SPREAD_COUNTS);
    Serial.print(F(", a channel usable): "));
    Serial.println(lineCalibrationLooksReal(cal) ? F("yes") : F("NO"));
}

void printCounts(const __FlashStringHelper *name, const uint16_t (&counts)[IR_CHANNEL_COUNT])
{
    Serial.print(F("#   "));
    Serial.print(name);
    Serial.print(F(" {"));
    for (uint8_t ch = 0; ch < IR_CHANNEL_COUNT; ++ch) {
        if (ch != 0) {
            Serial.print(F(", "));
        }
        Serial.print(counts[ch]);
    }
    Serial.println('}');
}

void captureLog()
{
    Serial.print(F("# range so far:"));
    for (uint8_t ch = 0; ch < IR_CHANNEL_COUNT; ++ch) {
        Serial.print(' ');
        Serial.print(g_capture.black[ch] > g_capture.white[ch]
                         ? g_capture.black[ch] - g_capture.white[ch]
                         : 0);
    }
    Serial.println();
}

} // namespace

void captureFinish()
{
    const uint8_t usable = lineCalibrationFinish(g_capture);
    g_act = Activity::Idle;
    printCalibration(g_capture);
    if (usable == 0) {
        Serial.println(F("# no channel usable - nothing changed. k to try again"));
        return;
    }
    perceiverSetCalibration(g_pc, g_capture);
    g_calFromCapture = true;
    Serial.println(F("# in use now, until reset (v shows the line)"));
    if (!lineCalibrationLooksReal(g_capture)) {
        Serial.println(F("# does not look real: do not put it in the mission"));
        return;
    }
    Serial.println(F("# to keep it, put these in include/spec/tuning/LineSensor.h:"));
    printCounts(F("IR_CAL_WHITE_COUNTS"), g_capture.white);
    printCounts(F("IR_CAL_BLACK_COUNTS"), g_capture.black);
}

void useBuiltCalibration()
{
    perceiverSetCalibration(g_pc, lineCalibrationFromSpec());
}

void captureBegin()
{
    lineCalibrationReset(g_capture);
    g_act = Activity::Capture;
    g_lastLogMs = g_state.timestampMs;
    Serial.println(F("# capturing: slide every channel over white AND black, then f"));
}

void captureStep()
{
    lineCalibrationAccumulate(g_capture, g_state.irRaw);
    if (g_state.timestampMs - g_lastLogMs >= CAPTURE_LOG_MS) {
        g_lastLogMs = g_state.timestampMs;
        captureLog();
    }
}

void showCalibration()
{
    printCalibration(g_pc.cal);
}

} // namespace bench
