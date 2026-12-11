// ============================================================================
//  motion/MotionProfile.h  --  trapezoid speed profile, one axis (mm and mm/s, or deg and deg/s).
//  No hardware, no Arduino.h - testable under env:native.
//
//  Stepped on the reference trajectory, not the measured robot.
//  docs/architecture/modules/motion_profile.md
// ============================================================================

#pragma once

#include <math.h>

// Next signed speed. `remaining` is the signed distance left; accelerates at `accel` up to `vMax`
// and brakes at `decel` (0 or less: `accel`) as late as possible to arrive at `vEnd` (0 = stop,
// vMax = pass through).
inline float profileStep(float v, float remaining, float vMax, float accel, float vEnd, float dtS,
                         float decel = 0.0f)
{
    const float dec = decel > 0.0f ? decel : accel;
    const float dir = remaining >= 0.0f ? 1.0f : -1.0f;
    const float rem = remaining * dir;
    const float cap = vMax > 0.0f ? vMax : 0.0f;
    const float end = vEnd < 0.0f ? 0.0f : (vEnd > cap ? cap : vEnd);

    // Fastest speed from which `accel` can still reach `end` within `rem`.
    const float brake = sqrtf(end * end + 2.0f * dec * rem);
    const float target = brake < cap ? brake : cap;

    float along = v * dir;        // negative if it points away from the target
    const float step = dec * dtS; // down
    const float up = accel * dtS;
    // The braking envelope only creeps toward zero: finish the stop once one step is enough.
    if (end == 0.0f && target <= step && along <= step && along >= -step) {
        return 0.0f;
    }
    // Rounding can leave the reference just over half of accel * dtS^2 from the target, where the
    // check above never passes and the reference rocks across it for ever. So within twice that,
    // land on the target, if the speed can get to `remaining / dtS` in this one tick.
    if (end == 0.0f && rem <= step * dtS && along <= step && rem <= (along + step) * dtS) {
        return remaining / dtS;
    }
    if (along < target) {
        along = along + up < target ? along + up : target;
    } else {
        along = along - step > target ? along - step : target;
    }
    return along * dir;
}
