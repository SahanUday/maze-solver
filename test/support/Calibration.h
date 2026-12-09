// A line calibration from two sweeps, every channel reading `first` and then `second`.
#pragma once

#include <initializer_list>
#include <stdint.h>

#include "sense/LineSense.h"

inline LineCalibration calibrationFrom(uint16_t first, uint16_t second)
{
    LineCalibration cal;
    lineCalibrationReset(cal);
    for (const uint16_t level : {first, second}) {
        uint16_t counts[IR_CHANNEL_COUNT];
        for (uint16_t &c : counts) {
            c = level;
        }
        lineCalibrationAccumulate(cal, counts);
    }
    lineCalibrationFinish(cal);
    return cal;
}
