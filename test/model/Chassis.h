// ============================================================================
//  model/Chassis.h  --  the robot's body, wheels and odometer as the host world moves them. Only
//  the simulator reads these; the firmware's are in include/spec/. Tags: include/spec/README.md.
// ============================================================================

#pragma once

namespace model
{

// ---- Body ------------------------------------------------- <<TBD HARDWARE>> --
// From the wheel axle, with a ruler (#54).
constexpr float NOSE_MM = 89.0f;            // to the front of the body
constexpr float BODY_HALF_WIDTH_MM = 90.0f; // to a tyre's outer edge
// To the back of the body, from the CAD model (SolidWorks, 2026-11-27): the rear plate is 72 mm
// behind the axle, and 90 takes in the parts mounted on it.
constexpr float TAIL_MM = 90.0f;

// ---- Outline ------------------------------------------------- [MEASURED] --
// Points on the robot's outline, (ahead of the axle, to the left of the centreline) in mm, from the
// CAD model (SolidWorks, 2026-11-27): the IR board's front edge 87 ahead, the tyres 186 mm across
// (67 mm tall, so 33.5 ahead and behind the axle), the rear plate 90 behind with its corners ~110
// from the axle's middle. What a wall may not enter; touching one stops the robot, wheels slipping.
struct OutlinePoint {
    float ahead;
    float left;
};
constexpr OutlinePoint OUTLINE[] = {
    {NOSE_MM, 0.0f},  {87.0f, 40.0f},    {87.0f, -40.0f},    {75.0f, 60.0f},
    {75.0f, -60.0f},  {33.5f, 93.0f},    {33.5f, -93.0f},    {0.0f, 93.0f},
    {0.0f, -93.0f},   {-33.5f, 93.0f},   {-33.5f, -93.0f},   {-60.0f, 75.0f},
    {-60.0f, -75.0f}, {-TAIL_MM, 63.0f}, {-TAIL_MM, -63.0f}, {-TAIL_MM, 0.0f}};
constexpr float OUTLINE_REACH_MM = 110.0f; // the farthest point from the axle's middle

// ---- Wheels ---------------------------------------------------- [MEASURED] --
// A rolling wheel keeps going down to this duty (on the stand, PR #28). To start: MOTOR_MIN_PWM_*.
constexpr double KEEP_ROLLING_DUTY = 110.0;

// ---- Wheel response --------------------------------------- <<TBD HARDWARE>> --
// Duty per mm/s above the keep-rolling duty, left wheel; today the controller's own gain. Measure
// speed against duty at three levels (#54).
constexpr float WHEEL_DUTY_PER_MM_S = 1.15f;
constexpr double RIGHT_WHEEL_GAIN = 0.8; // the right wheel is weaker
constexpr double WHEEL_LAG_S = 0.02;     // time constant of a speed step
// The wheels as the robot ran them on the maze floor, 2026-12-08, battery full (spec/tuning/
// KeptRun.h): left 51 + 0.80 x speed, right 80 + 0.76 x speed. world::measuredWheels() sets them;
// the default stays the model above, which every test was written against.
constexpr double MEASURED_KEEP_ROLLING_DUTY = 51.0;
constexpr double MEASURED_KEEP_ROLLING_RIGHT = 80.0 / 51.0;
constexpr double MEASURED_DUTY_PER_MM_S = 0.80;
constexpr double MEASURED_RIGHT_WHEEL_GAIN = 0.80 / 0.76;

// ---- Odometer ---------------------------------------------- <<TBD HARDWARE>> --
// True mm per count over the spec's. Tape-measure 2 m against the counts (#54).
constexpr float ODOMETER_SCALE_ERROR = 1.003f;

} // namespace model
