// ============================================================================
//  spec/tuning/RoutePlan.h  --  the robot's motion costs that the route planner minimises
//  (lib/maze/Cost.h): the estimated time of a run.
//  docs/architecture/decisions/0035-cost-the-route-by-estimated-time.md
// ============================================================================

#pragma once

#include <stdint.h>

// ---- Route time ------------------------------------------ <<TBD CALIBRATION>> --
// What the fast run takes, since it is the run that is timed (ADR 0038). A straight of k tiles is a
// trapezoid at its speed and what it reaches speeding up and braking; a corner is rolled as an arc,
// and with the 0.12 s that the model adds to each straight costs about 0.3 s (the fast run's logs
// of 2026-12-09). A half turn is only ever made at a start. Estimates: with these a route has fewer
// tiles even at a turn or two more, where the stand-ins before (300 mm/s, 1.5 s a turn) saved
// turns.
constexpr float ROUTE_SPEED_MM_S = 600.0f;
constexpr float ROUTE_ACCEL_MM_S2 = 5000.0f;
constexpr uint16_t ROUTE_TURN_90_MS = 200;
constexpr uint16_t ROUTE_TURN_180_MS = 400;
constexpr uint16_t ROUTE_TICK_MS = 10; // the planner's unit of time
