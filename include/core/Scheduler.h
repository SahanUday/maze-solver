// ============================================================================
//  core/Scheduler.h  --  fixed-period tick timing. No hardware, no Arduino.h -
//  testable under env:native.
// ============================================================================

#pragma once

#include <stdint.h>

// True once per period; resyncs instead of bursting when more than a period behind.
inline bool tickDue(uint32_t nowMs, uint32_t &nextTickMs, uint16_t periodMs)
{
    if (static_cast<int32_t>(nowMs - nextTickMs) < 0) {
        return false;
    }
    nextTickMs += periodMs;
    if (static_cast<int32_t>(nowMs - nextTickMs) > 0) {
        nextTickMs = nowMs;
    }
    return true;
}
