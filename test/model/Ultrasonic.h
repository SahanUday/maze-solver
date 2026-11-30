// ============================================================================
//  model/Ultrasonic.h  --  what the ultrasonic modules give the host world. Only the simulator
//  reads these. Tags: include/spec/README.md.
// ============================================================================

#pragma once

namespace model
{

// ---- Dead zone ------------------------------------------------ [MEASURED] --
// The front module hears nothing closer than this (bench, PR #17).
constexpr float US_DEAD_ZONE_MM = 30.0f;

// ---- Beam ------------------------------------------------------ [MEASURED] --
// An HC-SR04 hears the nearest face within about 15 degrees of its axis (datasheet), but only one
// met close to square on: a wall met at a glancing angle sends the sound away. In a corridor the
// real front module reads the far wall (800-1100 mm), not the side walls; driving past a wall's end
// (2026-11-30) a side module lost the wall and found the next one where they were, within a
// reading (~9 mm): the faces echo only within a few degrees of square. The beam is cast as
// US_BEAM_RAYS rays across +-US_BEAM_HALF_DEG.
constexpr float US_BEAM_HALF_DEG = 15.0f;
constexpr int US_BEAM_RAYS = 7;
constexpr float US_ECHO_MAX_INCIDENCE_DEG = 5.0f;

// ---- Noise ------------------------------------------------ <<TBD HARDWARE>> --
// 1 sigma. The bench read 0 to 2.4 mm at 100 to 300 mm; log 1 m on a wall (#54).
constexpr float US_NOISE_MM = 3.0f;

} // namespace model
