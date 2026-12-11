// ============================================================================
//  tools/bench/console.cpp  --  the serial console: collect a typed line and run the command it
//  names.
// ============================================================================

#include <string.h>

#include "bench.h"
#include "commands.h"
#include "app/heading_estimator.h"
#include "spec/tuning/Motion.h"

namespace bench
{

namespace
{

constexpr uint16_t ABORT_QUIET_MS = 100; // after a stop, the rest of the typed line is dropped
constexpr uint8_t LINE_MAX = 40;

// Serial input.
char g_line[LINE_MAX + 1];
uint8_t g_lineLen = 0;
bool g_lineOverflow = false;
uint32_t g_dropUntilMs = 0;

} // namespace

void runCommand(char *line)
{
    char *cmd = strtok(line, " \t");
    if (cmd == nullptr) {
        return;
    }
    char *a1 = strtok(nullptr, " \t");
    char *a2 = strtok(nullptr, " \t");
    char *a3 = strtok(nullptr, " \t");
    char *a4 = strtok(nullptr, " \t");
    char *a5 = strtok(nullptr, " \t");
    char *a6 = strtok(nullptr, " \t");
    const bool moving = strcmp(cmd, "o") == 0 || strcmp(cmd, "s") == 0 || strcmp(cmd, "t") == 0 ||
                        strcmp(cmd, "sf") == 0 || strcmp(cmd, "a") == 0;

    // During a capture only f and x mean something; the motors stay off.
    if (g_act == Activity::Capture) {
        if (strcmp(cmd, "f") == 0) {
            captureFinish();
        } else if (strcmp(cmd, "x") == 0) {
            stopActivity(F("stopped"));
        } else {
            Serial.println(F("# capturing: f to finish, x to abandon"));
        }
        return;
    }

    if (moving && (cmd[0] == 's' || cmd[0] == 't' || cmd[0] == 'a') && !g_imuPresent) {
        Serial.println(F("# refused: no gyro, so no heading to hold"));
    } else if (strcmp(cmd, "h") == 0 || strcmp(cmd, "?") == 0) {
        printHelp();
    } else if (strcmp(cmd, "p") == 0) {
        printSettings();
    } else if (strcmp(cmd, "w") == 0) {
        printStatusHeader();
        printStatus();
        Serial.print(F("# slowest tick since the last w: "));
        Serial.print(g_tickMaxUs);
        Serial.print(F(" us of "));
        Serial.print(CONTROL_LOOP_PERIOD_MS * 1000u);
        Serial.println(F(" us"));
        g_tickMaxUs = 0;
    } else if (strcmp(cmd, "v") == 0) {
        cmdStream(a1);
    } else if (strcmp(cmd, "z") == 0) {
        g_encZeroL = g_state.encoderCountL;
        g_encZeroR = g_state.encoderCountR;
        odometryReset(g_pc.odo);
        Serial.println(F("# odometer and encoders zeroed"));
    } else if (strcmp(cmd, "b") == 0) {
        Serial.println(F("# hold the robot still..."));
        if (headingEstimatorRezero()) {
            Serial.println(F("# heading is 0 here"));
        }
        g_tickMaxUs = 0; // the capture blocks; it is not a slow tick
    } else if (strcmp(cmd, "m") == 0) {
        cmdMeasure(a1, a2);
    } else if (strcmp(cmd, "ck") == 0) {
        checkBegin(true);
    } else if (strcmp(cmd, "cc") == 0) {
        checkBegin(false);
    } else if (strcmp(cmd, "k") == 0) {
        captureBegin();
    } else if (strcmp(cmd, "f") == 0) {
        Serial.println(F("# no capture running: k first"));
    } else if (strcmp(cmd, "save") == 0) {
        saveCapture();
    } else if (strcmp(cmd, "cal") == 0) {
        showCalibration();
    } else if (strcmp(cmd, "o") == 0) {
        cmdOpen(a1, a2, a3);
    } else if (strcmp(cmd, "s") == 0) {
        cmdStraight(a1, a2, false);
    } else if (strcmp(cmd, "sf") == 0) {
        cmdStraight(a1, a2, true);
    } else if (strcmp(cmd, "t") == 0) {
        cmdTurn(a1);
    } else if (strcmp(cmd, "a") == 0) {
        cmdArc(a1, a2, a3, a4, a5, a6);
    } else if (strcmp(cmd, "la") == 0) {
        cmdLead(a1);
    } else if (strcmp(cmd, "rq") == 0) {
        cmdRamp(a1);
    } else if (strcmp(cmd, "use") == 0) {
        cmdUse(a1);
    } else if (strcmp(cmd, "g") == 0) {
        cmdGains(a1, a2, a3, a4, a5);
    } else if (strcmp(cmd, "x") == 0) {
        Serial.println(F("# nothing running"));
    } else {
        Serial.println(F("# unknown command (h for help)"));
    }
}

// Collect a line. While something runs (except a capture, which takes f and x), any byte
// stops it, and the rest of what was typed is dropped.
void pollSerial(uint32_t nowMs)
{
    while (Serial.available() > 0) {
        const int c = Serial.read();
        if (g_act != Activity::Idle && g_act != Activity::Capture) {
            stopActivity(F("stopped by a key"));
            g_dropUntilMs = nowMs + ABORT_QUIET_MS;
            g_lineLen = 0;
            continue;
        }
        if (static_cast<int32_t>(nowMs - g_dropUntilMs) < 0) {
            g_dropUntilMs = nowMs + ABORT_QUIET_MS;
            continue;
        }
        if (c == '\n' || c == '\r') {
            if (g_lineOverflow) {
                Serial.println(F("# line too long"));
            } else if (g_lineLen > 0) {
                g_line[g_lineLen] = '\0';
                runCommand(g_line);
            }
            g_lineLen = 0;
            g_lineOverflow = false;
        } else if (g_lineLen < LINE_MAX) {
            g_line[g_lineLen++] = static_cast<char>(c);
        } else {
            g_lineOverflow = true;
        }
    }
}

} // namespace bench
