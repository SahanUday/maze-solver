// ============================================================================
//  tools/bench/commands.h  --  the entry points of each part, for the console (console.cpp) and the
//  tick (main.cpp).
// ============================================================================

#pragma once

#include <stdint.h>

class __FlashStringHelper;

namespace bench
{

// drive.cpp
void drive(int16_t left, int16_t right);
void motorsStart();
void motorsStop();

// status.cpp: `w`, `v`
void readSensors();
void printStatusHeader();
void printStatus();
void cmdStream(char *a1);
void streamTick();

// help.cpp: `h`, `p`
void printHelp();
void printSettings();

// measure.cpp: `m`
void cmdMeasure(char *a1, char *a2);
void measureStep();
void measureFinish();

// line_calibration.cpp: `k`, `f`, `save`, `cal`
void loadStoredCalibration();
void captureBegin();
void captureStep();
void captureFinish();
void saveCapture();
void showCalibration();

// open_loop.cpp: `o`
void cmdOpen(char *a1, char *a2, char *a3);
void openTick();
void openEnd(const __FlashStringHelper *why);

// moves.cpp: `s`, `sf`, `t`, `use`, `g`
void cmdStraight(char *a1, char *a2, bool fast);
void cmdTurn(char *a1);
void cmdUse(const char *a1);
void cmdGains(const char *a1, const char *a2, const char *a3, const char *a4, const char *a5);
void moveTick();
void moveEnd(const __FlashStringHelper *why);

// arc.cpp: `a`, `rq`, `la`
void cmdArc(char *a1, char *a2, char *a3, char *a4, char *a5, char *a6);
void cmdRamp(const char *a1);
void cmdLead(const char *a1);
void arcTick();
void arcEnd(const __FlashStringHelper *why);

// start_check.cpp: `ck`, `cc`
void checkBegin(bool keep);
void checkTick();

// main.cpp
void stopActivity(const __FlashStringHelper *why);

// console.cpp
void pollSerial(uint32_t nowMs);

} // namespace bench
