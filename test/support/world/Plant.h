// The robot's body in the arena: two wheels with stiction, a pose, the wall that stops the nose,
// and its outline, which no wall may enter: touching one holds the robot where it is while the
// wheels slip (the encoders count on).
#pragma once

#include <math.h>
#include <stdint.h>

#include "../../model/Chassis.h"
#include "Angles.h"
#include "Arena.h"
#include "motion/DriveCommand.h"
#include "spec/fixed/Hardware.h"
#include "spec/measurements/Robot.h"

namespace world
{

constexpr double STEP_S = 0.001; // a control tick is CONTROL_LOOP_PERIOD_MS of these

struct Plant {
    // Wheel speeds (mm/s) and positions (mm); the pose in the arena (mm, deg).
    double v[2] = {0, 0};
    double pos[2] = {0, 0};
    double x = 0;
    double y = 0;
    double yawDeg = 0;
    double yawRateDps = 0;
    // A stopped wheel needs MOTOR_MIN_PWM_* x `sticking` duty to start; a rolling one needs
    // `sustain` (x `sustainRight` for the right wheel) to go on.
    float sticking = 1.0f;
    double sustain = model::KEEP_ROLLING_DUTY;
    double sustainRight = 1.0;
    // Duty per mm/s above `sustain`, left wheel; the right wheel's is this / rightGain.
    double dutyPerMmS = model::WHEEL_DUTY_PER_MM_S;
    double rightGain = model::RIGHT_WHEEL_GAIN;
    ClearanceCache clearance;
    // Whether walls stop the outline (off: only the nose stops at a wall ahead, as before).
    bool outline = true;
    uint32_t contactMs = 0; // time spent with the outline against a wall
    int contactPoint = -1;  // the outline point of the latest contact (model::OUTLINE)

    float headingRad() const
    {
        return static_cast<float>(yawDeg) * DEG_TO_RAD_F;
    }

    // The IR array's centre, ahead of the axle.
    Xy arrayCentre() const
    {
        const float a = headingRad();
        return {static_cast<float>(x) + IR_ARRAY_FORWARD_OFFSET_MM * cosf(a),
                static_cast<float>(y) + IR_ARRAY_FORWARD_OFFSET_MM * sinf(a)};
    }

    // Distance from the axle along `angleDeg` to the nearest wall.
    float ray(const Arena &arena, float angleDeg) const
    {
        const float a = angleDeg * DEG_TO_RAD_F;
        return arena.ray(static_cast<float>(x), static_cast<float>(y), cosf(a), sinf(a));
    }

    // A wall in front is within the nose.
    bool blocked(const Arena &arena)
    {
        const float nose = model::NOSE_MM;
        return !clearance.noWallWithin(arena, static_cast<float>(x), static_cast<float>(y), nose) &&
               ray(arena, static_cast<float>(yawDeg)) <= nose;
    }

    // Whether the outline at this pose enters one of the walls `near`.
    static bool touches(const Arena &arena, double px, double py, double yaw, const int *near,
                        int count)
    {
        if (count == 0) {
            return false;
        }
        const float c = static_cast<float>(cos(yaw * DEG_TO_RAD));
        const float s = static_cast<float>(sin(yaw * DEG_TO_RAD));
        int k = 0;
        for (const model::OutlinePoint &o : model::OUTLINE) {
            const float wx = static_cast<float>(px) + o.ahead * c - o.left * s;
            const float wy = static_cast<float>(py) + o.ahead * s + o.left * c;
            if (arena.insideWall(wx, wy, near, count)) {
                lastTouch() = k;
                return true;
            }
            ++k;
        }
        return false;
    }
    static int &lastTouch()
    {
        static int k = -1;
        return k;
    }

    // One control tick of `cmd`.
    void step(const DriveCommand &cmd, const Arena &arena)
    {
        int near[16];
        const int nearCount = outline ? arena.near(static_cast<float>(x), static_cast<float>(y),
                                                   model::OUTLINE_REACH_MM + 20.0f, near, 16)
                                      : 0;
        const double duty[2] = {cmd.enable ? static_cast<double>(cmd.left) : 0.0,
                                cmd.enable ? static_cast<double>(cmd.right) : 0.0};
        const double k[2] = {dutyPerMmS, dutyPerMmS / rightGain};
        const double start[2] = {MOTOR_MIN_PWM_L * sticking, MOTOR_MIN_PWM_R * sticking};
        for (int ms = 0; ms < CONTROL_LOOP_PERIOD_MS; ++ms) {
            for (int w = 0; w < 2; ++w) {
                const double a = fabs(duty[w]);
                const double sgn = duty[w] >= 0 ? 1.0 : -1.0;
                double ss = 0.0;
                const double keep = sustain * (w == 1 ? sustainRight : 1.0);
                if (a >= keep && (fabs(v[w]) > 2.0 || a >= start[w])) {
                    ss = sgn * (a - keep) / k[w];
                }
                v[w] += (ss - v[w]) * (STEP_S / model::WHEEL_LAG_S);
                if (v[0] + v[1] > 0 && blocked(arena)) {
                    v[w] = 0.0;
                }
                pos[w] += v[w] * STEP_S;
            }
            yawRateDps = (v[1] - v[0]) / TRACK_WIDTH_MM * RAD_TO_DEG;
            const double nYaw = yawDeg + yawRateDps * STEP_S;
            const double mid = 0.5 * (v[0] + v[1]);
            const double a = nYaw * DEG_TO_RAD;
            const double nx = x + mid * cos(a) * STEP_S;
            const double ny = y + mid * sin(a) * STEP_S;
            if (touches(arena, nx, ny, nYaw, near, nearCount) &&
                !touches(arena, x, y, yawDeg, near, nearCount)) {
                ++contactMs;
                contactPoint = lastTouch();
                yawRateDps = 0.0;
                // The wall stops the turning; the robot may still roll along its heading, if that
                // takes it no closer. Otherwise the pose holds and the wheels slip.
                const double ha = yawDeg * DEG_TO_RAD;
                const double tx = x + mid * cos(ha) * STEP_S;
                const double ty = y + mid * sin(ha) * STEP_S;
                if (!touches(arena, tx, ty, yawDeg, near, nearCount)) {
                    x = tx;
                    y = ty;
                }
                continue;
            }
            if (touches(arena, nx, ny, nYaw, near, nearCount)) {
                ++contactMs; // already in contact (placed there): let it move out
            }
            yawDeg = nYaw;
            x = nx;
            y = ny;
        }
    }
};

} // namespace world
