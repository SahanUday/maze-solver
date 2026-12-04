// ============================================================================
//  spec/tuning/RoutePlan.h  --  the robot's motion costs that the route planner minimises
//  (lib/maze/Cost.h): the estimated time of a run.
//  docs/architecture/decisions/0035-cost-the-route-by-estimated-time.md
// ============================================================================

#pragma once

#include <stdint.h>

// ---- Route time ------------------------------------------ <<TBD CALIBRATION>> --
// A straight of k tiles starts and ends at rest (a trapezoid speed profile); a turn is a pivot.
// Stand-ins until the robot tests (#54) measure the fast level: the design document's 300 mm/s
// target, the explorer's slip-free acceleration (tuning/Motion.h), and turn times from the 40
// logged turns (1.3-2.7 s, settle included).
constexpr float ROUTE_SPEED_MM_S = 300.0f;
constexpr float ROUTE_ACCEL_MM_S2 = 500.0f;
constexpr uint16_t ROUTE_TURN_90_MS = 1500;
constexpr uint16_t ROUTE_TURN_180_MS = 2700;
constexpr uint16_t ROUTE_TICK_MS = 10; // the planner's unit of time
