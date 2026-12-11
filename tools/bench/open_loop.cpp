// ============================================================================
//  tools/bench/open_loop.cpp  --  `o`: a fixed duty on each wheel, with the stall, distance and
//  wall cut-offs.
// ============================================================================

#include "bench.h"
#include "commands.h"
#include "spec/measurements/Robot.h"
#include "spec/tuning/Motion.h"

namespace bench
{

namespace
{

// `o`
int16_t g_openL = 0;
int16_t g_openR = 0;
uint16_t g_openMs = 0;
int32_t g_openStartL = 0;
int32_t g_openStartR = 0;
int32_t g_openHalfL = 0;
int32_t g_openHalfR = 0;
bool g_openHalfTaken = false;
int32_t g_openLogL = 0;
int32_t g_openLogR = 0;
uint16_t g_stillMs = 0;
int32_t g_lastEncL = 0;
int32_t g_lastEncR = 0;

} // namespace

void openBegin(int16_t left, int16_t right, uint16_t ms)
{
    g_openL = clampDuty16(left);
    g_openR = clampDuty16(right);
    g_openMs = ms > OPEN_MAX_MS ? OPEN_MAX_MS : ms;
    g_openStartL = g_openLogL = g_lastEncL = encL();
    g_openStartR = g_openLogR = g_lastEncR = encR();
    g_openHalfTaken = false;
    g_stillMs = 0;
    g_moveDist0 = g_per.motion.distMm;
    g_act = Activity::Open;
    g_actStartMs = g_lastLogMs = g_state.timestampMs;
    Serial.print(F("# open loop L "));
    Serial.print(g_openL);
    Serial.print(F(" R "));
    Serial.print(g_openR);
    Serial.print(F(" for "));
    Serial.print(g_openMs);
    Serial.println(F(" ms"));
    Serial.println(F("# open,t_ms,dutyL,dutyR,encL,encR,speedL_mm_s,speedR_mm_s,heading_deg,usF"));
    motorsStart();
    drive(g_openL, g_openR);
}

void openEnd(const __FlashStringHelper *why)
{
    motorsStop();
    g_act = Activity::Idle;
    const uint32_t ms = g_state.timestampMs - g_actStartMs;
    const int32_t dL = encL() - g_openStartL;
    const int32_t dR = encR() - g_openStartR;
    Serial.print(F("# open ended ("));
    Serial.print(why);
    Serial.print(F(") after "));
    Serial.print(ms);
    Serial.print(F(" ms: L "));
    Serial.print(dL);
    Serial.print(F(" counts "));
    Serial.print(static_cast<float>(dL) * MM_PER_ENCODER_COUNT, 1);
    Serial.print(F(" mm, R "));
    Serial.print(dR);
    Serial.print(F(" counts "));
    Serial.print(static_cast<float>(dR) * MM_PER_ENCODER_COUNT, 1);
    Serial.println(F(" mm"));
    if (g_openHalfTaken && ms > g_openMs / 2) {
        // The second half, where a wheel that started has reached its speed.
        const float s = static_cast<float>(ms - g_openMs / 2) / 1000.0f;
        Serial.print(F("# second-half speed L "));
        Serial.print(static_cast<float>(encL() - g_openHalfL) * MM_PER_ENCODER_COUNT / s, 1);
        Serial.print(F(" R "));
        Serial.print(static_cast<float>(encR() - g_openHalfR) * MM_PER_ENCODER_COUNT / s, 1);
        Serial.println(F(" mm/s"));
    }
}

void openTick()
{
    const uint32_t ms = g_state.timestampMs - g_actStartMs;
    if (!g_openHalfTaken && ms >= g_openMs / 2) {
        g_openHalfL = encL();
        g_openHalfR = encR();
        g_openHalfTaken = true;
    }
    if (g_state.timestampMs - g_lastLogMs >= MOVE_LOG_MS) {
        const float s = static_cast<float>(g_state.timestampMs - g_lastLogMs) / 1000.0f;
        Serial.print(F("open,"));
        Serial.print(ms);
        printCsv(g_openL);
        printCsv(g_openR);
        printCsv(encL() - g_openStartL);
        printCsv(encR() - g_openStartR);
        printCsvF(static_cast<float>(encL() - g_openLogL) * MM_PER_ENCODER_COUNT / s, 0);
        printCsvF(static_cast<float>(encR() - g_openLogR) * MM_PER_ENCODER_COUNT / s, 0);
        printCsvF(g_per.motion.headingDeg, 1);
        printCsv(usValid(RobotState::kUsFront) ? g_state.distFrontMm : 0);
        Serial.println();
        g_openLogL = encL();
        g_openLogR = encR();
        g_lastLogMs = g_state.timestampMs;
    }

    // Pushing hard with neither wheel turning: a wall, a jam or a cable.
    const bool moved = encL() != g_lastEncL || encR() != g_lastEncR;
    g_lastEncL = encL();
    g_lastEncR = encR();
    const int16_t peak = max(abs(g_openL), abs(g_openR));
    g_stillMs = (!moved && peak >= PUSH_DUTY && ms >= PUSH_GRACE_MS)
                    ? static_cast<uint16_t>(g_stillMs + CONTROL_LOOP_PERIOD_MS)
                    : 0;

    const float travelled = g_per.motion.distMm - g_moveDist0;
    if (ms >= g_openMs) {
        openEnd(F("time"));
    } else if (g_stillMs >= PUSH_STILL_MS) {
        openEnd(F("STALLED: pushing, not moving"));
    } else if (travelled > DIST_CAP_MM || travelled < -DIST_CAP_MM) {
        openEnd(F("DISTANCE CAP"));
    } else if (g_openL > 0 && g_openR > 0 && usValid(RobotState::kUsFront) &&
               g_state.distFrontMm <= FRONT_CUT_MM && g_per.motion.speedMmS > FRONT_CUT_MIN_MM_S) {
        openEnd(F("FRONT CUT: wall ahead"));
    }
}

void cmdOpen(char *a1, char *a2, char *a3)
{
    long l = 0;
    long r = 0;
    long ms = 0;
    if (!parseLong(a1, l) || !parseLong(a2, r) || !parseLong(a3, ms) || ms <= 0) {
        Serial.println(F("# usage: o <dutyL> <dutyR> <ms>, e.g. o 300 300 800"));
        return;
    }
    if (l > DUTY_CAP || l < -DUTY_CAP || r > DUTY_CAP || r < -DUTY_CAP) {
        Serial.print(F("# duty capped at +-"));
        Serial.println(DUTY_CAP);
    }
    openBegin(clampDuty(l), clampDuty(r),
              static_cast<uint16_t>(ms > OPEN_MAX_MS ? OPEN_MAX_MS : ms));
}

} // namespace bench
