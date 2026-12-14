// ============================================================================
// sense/LineSense.h  --  per-channel calibration and black mask for the IR array. No hardware,
// no Arduino.h. Counts fall as reflection rises; normalized is 0 (white) .. 255 (black).
// docs/architecture/modules/line_sense.md
// ============================================================================

#pragma once

#include <stdint.h>

#include "spec/fixed/Hardware.h"
#include "spec/tuning/LineSensor.h"

struct LineCalibration {
    uint16_t white[IR_CHANNEL_COUNT]; // lowest count seen
    uint16_t black[IR_CHANNEL_COUNT]; // highest count seen
    uint32_t scale[IR_CHANNEL_COUNT]; // (255 << 16) / range; 0 = channel unusable
};

inline void lineCalibrationReset(LineCalibration &cal)
{
    for (uint8_t ch = 0; ch < IR_CHANNEL_COUNT; ++ch) {
        cal.white[ch] = ADC_FULL_SCALE_COUNTS;
        cal.black[ch] = 0;
        cal.scale[ch] = 0;
    }
}

// Call for every sweep while passing over both white and black.
inline void lineCalibrationAccumulate(LineCalibration &cal,
                                      const uint16_t (&counts)[IR_CHANNEL_COUNT])
{
    for (uint8_t ch = 0; ch < IR_CHANNEL_COUNT; ++ch) {
        if (counts[ch] < cal.white[ch]) {
            cal.white[ch] = counts[ch];
        }
        if (counts[ch] > cal.black[ch]) {
            cal.black[ch] = counts[ch];
        }
    }
}

// Bit per usable channel.
inline uint8_t lineCalibrationUsable(const LineCalibration &cal)
{
    uint8_t usable = 0;
    for (uint8_t ch = 0; ch < IR_CHANNEL_COUNT; ++ch) {
        if (cal.scale[ch] != 0) {
            usable = static_cast<uint8_t>(usable | (1u << ch));
        }
    }
    return usable;
}

// Some channels usable, whites high and not all alike: rejects a blank store or an unpowered
// array.
inline bool lineCalibrationLooksReal(const LineCalibration &cal)
{
    uint16_t lo = UINT16_MAX;
    uint16_t hi = 0;
    for (uint8_t ch = 0; ch < IR_CHANNEL_COUNT; ++ch) {
        lo = cal.white[ch] < lo ? cal.white[ch] : lo;
        hi = cal.white[ch] > hi ? cal.white[ch] : hi;
    }
    return lineCalibrationUsable(cal) != 0 && lo >= IR_CAL_WHITE_MIN_COUNTS &&
           static_cast<uint16_t>(hi - lo) >= IR_CAL_WHITE_SPREAD_COUNTS;
}

// The only division. A range under LINE_CAL_MIN_SPAN_COUNTS is not usable.
inline uint8_t lineCalibrationFinish(LineCalibration &cal)
{
    for (uint8_t ch = 0; ch < IR_CHANNEL_COUNT; ++ch) {
        const uint16_t range = cal.black[ch] > cal.white[ch]
                                   ? static_cast<uint16_t>(cal.black[ch] - cal.white[ch])
                                   : static_cast<uint16_t>(0);
        if (range >= LINE_CAL_MIN_SPAN_COUNTS) {
            cal.scale[ch] = (255UL << 16) / range;
        } else {
            cal.scale[ch] = 0;
        }
    }
    return lineCalibrationUsable(cal);
}

// The calibration this build carries.
inline LineCalibration lineCalibrationFromSpec()
{
    LineCalibration cal{};
    for (uint8_t ch = 0; ch < IR_CHANNEL_COUNT; ++ch) {
        cal.white[ch] = IR_CAL_WHITE_COUNTS[ch];
        cal.black[ch] = IR_CAL_BLACK_COUNTS[ch];
    }
    lineCalibrationFinish(cal);
    return cal;
}

// An unusable channel reads 0.
inline void lineNormalize(const LineCalibration &cal, const uint16_t (&counts)[IR_CHANNEL_COUNT],
                          uint8_t (&norm)[IR_CHANNEL_COUNT])
{
    for (uint8_t ch = 0; ch < IR_CHANNEL_COUNT; ++ch) {
        if (cal.scale[ch] == 0 || counts[ch] <= cal.white[ch]) {
            norm[ch] = 0;
            continue;
        }
        const uint32_t range = cal.black[ch] - cal.white[ch];
        uint32_t delta = counts[ch] - cal.white[ch];
        if (delta > range) {
            delta = range;
        }
        norm[ch] = static_cast<uint8_t>((delta * cal.scale[ch] + (1UL << 15)) >> 16);
    }
}

// Bit = black, with hysteresis between OFF and ON.
inline uint8_t lineMaskUpdate(const uint8_t (&norm)[IR_CHANNEL_COUNT], uint8_t previous)
{
    constexpr uint8_t on = (255u * LINE_MASK_ON_PCT) / 100;
    constexpr uint8_t off = (255u * LINE_MASK_OFF_PCT) / 100;
    static_assert(off < on, "LINE_MASK_OFF_PCT must be below LINE_MASK_ON_PCT");

    uint8_t mask = previous;
    for (uint8_t ch = 0; ch < IR_CHANNEL_COUNT; ++ch) {
        if (norm[ch] >= on) {
            mask = static_cast<uint8_t>(mask | (1u << ch));
        } else if (norm[ch] <= off) {
            mask = static_cast<uint8_t>(mask & ~(1u << ch));
        }
    }
    return mask;
}
