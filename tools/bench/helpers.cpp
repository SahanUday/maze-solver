// ============================================================================
//  tools/bench/helpers.cpp  --  small shared helpers: duty clamp, encoder counts, parsing, CSV
//  fields.
// ============================================================================

#include <math.h>
#include <stdlib.h>

#include "bench.h"

namespace bench
{

int16_t clampDuty(long d)
{
    return static_cast<int16_t>(d > DUTY_CAP ? DUTY_CAP : (d < -DUTY_CAP ? -DUTY_CAP : d));
}

int16_t clampDuty16(int16_t d)
{
    return clampDuty(static_cast<long>(d));
}

int32_t encL()
{
    return g_state.encoderCountL - g_encZeroL;
}

int32_t encR()
{
    return g_state.encoderCountR - g_encZeroR;
}

bool usValid(uint8_t bit)
{
    return (g_state.usValid & bit) != 0;
}

bool parseLong(const char *tok, long &out)
{
    if (tok == nullptr) {
        return false;
    }
    char *end = nullptr;
    out = strtol(tok, &end, 10);
    return end != tok && *end == '\0';
}

bool parseFloat(const char *tok, float &out)
{
    if (tok == nullptr) {
        return false;
    }
    char *end = nullptr;
    out = static_cast<float>(strtod(tok, &end));
    // strtod reads "nan" and "inf"; every range check downstream is false for NaN, so refuse both
    // here.
    return end != tok && *end == '\0' && isfinite(out);
}

void printCsv(int32_t v)
{
    Serial.print(',');
    Serial.print(v);
}

void printCsvF(float v, uint8_t digits)
{
    Serial.print(',');
    Serial.print(v, digits);
}

} // namespace bench
