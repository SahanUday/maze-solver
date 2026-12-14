// ============================================================================
// spec/tuning/LineSensor.h  --  line calibration limits and black / white thresholds.
// ============================================================================

#pragma once

#include <stdint.h>
#include "spec/fixed/Hardware.h"

// ---- Line detection --------------------------------------------- [TUNED] --
// A channel whose white-to-black range is below the minimum is unusable.
constexpr uint16_t LINE_CAL_MIN_SPAN_COUNTS = 30;

// Normalized 0 (white) .. 255 (black): a channel turns black above ON and white below OFF.
constexpr uint8_t LINE_MASK_ON_PCT = 60;
constexpr uint8_t LINE_MASK_OFF_PCT = 40;
// The narrowest hysteresis band must clear the noise, or the mask flickers (host model).
static_assert(static_cast<uint32_t>(LINE_CAL_MIN_SPAN_COUNTS) *
                      (LINE_MASK_ON_PCT - LINE_MASK_OFF_PCT) / 100 >=
                  6u * ADC_NOISE_COUNTS,
              "LINE_CAL_MIN_SPAN_COUNTS is too small for the hysteresis band against ADC noise");

// ---- Stored calibration check ---------------------------------- [DESIGN] --
// Whites lower than this, or all alike, mean an unpowered emitter, not a calibration.
constexpr uint16_t IR_CAL_WHITE_MIN_COUNTS = 400;
constexpr uint16_t IR_CAL_WHITE_SPREAD_COUNTS = 15;
