// ============================================================================
// sense/Perception.h  --  RobotState in, one derived Perception per tick: distance, walls, line,
// floor, incline. No hardware, no Arduino.h. docs/architecture/modules/perception.md
// ============================================================================

#pragma once

#include <stdint.h>

#include "core/MathUtil.h"
#include "sense/FloorPattern.h"
#include "sense/LineSense.h"
#include "sense/LineView.h"
#include "motion/MotionTypes.h"
#include "sense/Odometry.h"
#include "spec/fixed/Hardware.h"
#include "spec/measurements/Robot.h"
#include "spec/tuning/FloorPattern.h"
#include "spec/tuning/WallFollow.h"
#include "core/RobotState.h"
#include "sense/Tilt.h"
#include "sense/WallSense.h"

struct Perception {
    MotionFeedback motion;
    int16_t inclineCounts = 0; // nose-up slope in accel counts; see Tilt.h
    WallView walls;
    // How long neither side sensor has been usable (a sensor failure, not an open side).
    uint16_t sideBlindMs = 0;
    LineView line;
    FloorClass floor = FloorClass::Black; // the line view, and "nothing under the array"
    float whiteRunMm = 0.0f; // how far the array has run over white without a break (WhiteRun)
};

// The IR array's line on the odometer: floor patterns are lengths along its path.
inline float arrayPosMm(const MotionFeedback &fb)
{
    return fb.distMm + IR_ARRAY_FORWARD_OFFSET_MM;
}

struct PerceiveParams {
    float mmPerCount = MM_PER_ENCODER_COUNT;
    uint16_t dtMs = CONTROL_LOOP_PERIOD_MS;
    float sideFrozenMm = SIDE_FROZEN_MM;   // an unchanging side reading over this travel is frozen
    float frontFrozenMm = FRONT_FROZEN_MM; // an unchanging front reading over this travel is frozen
    WallParams wall;
    float irPitchMm = IR_SENSOR_PITCH_MM;
    bool irD1OnRight = IR_D1_ON_RIGHT;
    uint16_t irAirCounts = IR_AIR_COUNTS; // see classifyFloor(); 0 = no air detection
    uint8_t irAirChannels = IR_AIR_CHANNELS;
    float whiteGlitchMm = FINISH_GLITCH_MM; // a shorter break in the white is bridged
};

// Median of the last three distinct echoes: drops a stray echo, costs one echo of delay.
struct EchoMedian {
    uint16_t v[3] = {0, 0, 0}; // newest first
    uint8_t n = 0;
    uint16_t last = 0; // the raw reading that was last pushed
};

struct Perceiver {
    Odometry odo;
    uint16_t sideLastMm[2] = {0, 0}; // left, right: last reading, and the odometer where it changed
    float sideSinceMm[2] = {0.0f, 0.0f};
    uint16_t sideBlindMs = 0;
    uint16_t frontLastMm = 0; // last front reading, and the odometer where it last changed
    float frontSinceMm = 0.0f;
    EchoMedian median[2]; // left, right
    LineCalibration cal{};
    uint8_t usable = 0; // channels the calibration accepted
    uint8_t mask = 0;   // black channels, with hysteresis
    uint8_t norm[IR_CHANNEL_COUNT] = {0, 0, 0, 0, 0, 0, 0, 0};
    WhiteRun white;
};

inline void perceiverReset(Perceiver &pc)
{
    pc = Perceiver{};
}

inline void perceiverSetCalibration(Perceiver &pc, const LineCalibration &cal)
{
    pc.cal = cal;
    pc.usable = lineCalibrationUsable(cal);
    pc.mask = 0;
}

// A sensor repeating one value over `frozenMm` of travel is stuck. At rest nothing freezes.
inline bool sideFrozen(uint16_t &lastMm, float &sinceMm, bool valid, uint16_t mm, float distMm,
                       float frozenMm)
{
    if (!valid || mm != lastMm) {
        lastMm = mm;
        sinceMm = distMm;
        return false;
    }
    return absf(distMm - sinceMm) >= frozenMm;
}

// A repeated reading is not a new echo.
inline uint16_t echoMedian(EchoMedian &e, bool valid, uint16_t mm)
{
    if (valid && (e.n == 0 || mm != e.last)) {
        e.v[2] = e.v[1];
        e.v[1] = e.v[0];
        e.v[0] = mm;
        e.last = mm;
        if (e.n < 3) {
            ++e.n;
        }
    }
    if (e.n < 3) {
        return mm;
    }
    const uint16_t a = e.v[0];
    const uint16_t b = e.v[1];
    const uint16_t c = e.v[2];
    const uint16_t lo = a < b ? a : b;
    const uint16_t hi = a < b ? b : a;
    return c < lo ? lo : (c > hi ? hi : c);
}

inline void perceive(Perceiver &pc, const RobotState &state, const PerceiveParams &p,
                     Perception &out)
{
    odometryUpdate(pc.odo, state.encoderCountL, state.encoderCountR, p.mmPerCount, p.dtMs);

    out.motion.distMm = pc.odo.distMm;
    out.motion.speedMmS = pc.odo.speedMmS;
    out.motion.headingDeg = state.headingDeg;
    out.motion.yawRateDps = state.yawRateDps;
    out.inclineCounts = inclineCounts(state.imu, IMU_ACCEL_FORWARD_LEVEL_COUNTS);
    out.walls = wallView(state, p.wall);
    if (sideFrozen(pc.sideLastMm[0], pc.sideSinceMm[0], out.walls.leftValid, out.walls.leftMm,
                   pc.odo.distMm, p.sideFrozenMm)) {
        out.walls.leftValid = false;
        out.walls.left = false;
    }
    if (sideFrozen(pc.sideLastMm[1], pc.sideSinceMm[1], out.walls.rightValid, out.walls.rightMm,
                   pc.odo.distMm, p.sideFrozenMm)) {
        out.walls.rightValid = false;
        out.walls.right = false;
    }
    if (out.walls.frontValid) {
        if (out.walls.frontMm != pc.frontLastMm) {
            pc.frontLastMm = out.walls.frontMm;
            pc.frontSinceMm = pc.odo.distMm;
        }
        const float moved = pc.odo.distMm - pc.frontSinceMm;
        if (absf(moved) >= p.frontFrozenMm) {
            out.walls.frontValid = false;
            out.walls.front = false;
        }
    }
    // Median on the sides only: the step cell needs two agreeing front echoes, and a median would
    // hide strays from that check.
    {
        WallView &w = out.walls;
        w.leftMm = echoMedian(pc.median[0], w.leftValid, w.leftMm);
        w.rightMm = echoMedian(pc.median[1], w.rightValid, w.rightMm);
        w.left = w.leftValid && w.leftMm < p.wall.sideMm;
        w.right = w.rightValid && w.rightMm < p.wall.sideMm;
    }
    const bool blind = !out.walls.leftValid && !out.walls.rightValid;
    pc.sideBlindMs = blind ? satAddU16(pc.sideBlindMs, p.dtMs) : 0;
    out.sideBlindMs = pc.sideBlindMs;

    lineNormalize(pc.cal, state.irRaw, pc.norm);
    pc.mask = lineMaskUpdate(pc.norm, pc.mask);
    out.line = lineView(pc.norm, pc.mask, pc.usable, p.irPitchMm, p.irD1OnRight);
    out.floor = classifyFloor(out.line, state.irRaw, p.irAirCounts, p.irAirChannels);
    out.whiteRunMm = whiteRunStep(pc.white, out.floor, pc.odo.distMm, p.whiteGlitchMm);
}
