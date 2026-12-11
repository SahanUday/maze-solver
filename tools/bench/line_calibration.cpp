// ============================================================================
//  tools/bench/line_calibration.cpp  --  `k`, `f`, `save`, `cal`: calibrate the line sensor and
//  keep it in EEPROM, where the mission reads it.
// ============================================================================

#include "bench.h"
#include "commands.h"
#include "line_cal_store.h"
#include "sense/LineSense.h"

namespace bench
{

namespace
{

constexpr uint16_t CAPTURE_LOG_MS = 500;

// `k` / `f` / `save`
LineCalibration g_capture;
bool g_captureDone = false; // g_capture holds a finished capture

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
    g_captureDone = true;
    g_act = Activity::Idle;
    printCalibration(g_capture);
    if (usable == 0) {
        Serial.println(F("# no channel usable - nothing changed. k to try again"));
        return;
    }
    perceiverSetCalibration(g_pc, g_capture);
    g_calInUse = true;
    g_calFromCapture = true;
    Serial.println(F("# in use now (v shows the line). save to keep it for the mission"));
}

void saveCapture()
{
    if (!g_captureDone) {
        Serial.println(F("# nothing to save: k, slide over white and black, then f"));
        return;
    }
    if (!lineCalibrationLooksReal(g_capture)) {
        Serial.println(F("# refused: this capture does not look real (cal shows why). Not saved"));
        return;
    }
    const uint32_t t0 = micros();
    const bool ok = lineCalSave(g_capture); // read back inside
    const uint32_t us = micros() - t0;
    Serial.print(ok ? F("# saved and read back OK in ") : F("# SAVE FAILED: read back differs, "));
    Serial.print(us);
    Serial.println(F(" us"));
}

// At start-up: use the stored calibration, if there is one.
void loadStoredCalibration()
{
    LineCalibration cal;
    if (lineCalLoad(cal)) {
        perceiverSetCalibration(g_pc, cal);
        g_calInUse = true;
        Serial.println(lineCalibrationLooksReal(cal)
                           ? F("# line calibration loaded from EEPROM")
                           : F("# line calibration loaded, but it does NOT look real (cal)"));
    } else {
        Serial.println(F("# no line calibration in EEPROM: k, slide, f, save"));
    }
}

void captureBegin()
{
    lineCalibrationReset(g_capture);
    g_captureDone = false;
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
    if (g_calInUse) {
        printCalibration(g_pc.cal);
    } else {
        Serial.println(F("# no calibration in use: k, slide, f"));
    }
}

} // namespace bench
