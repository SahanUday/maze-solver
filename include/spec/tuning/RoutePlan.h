// ============================================================================
//  spec/tuning/RoutePlan.h  --  the robot's motion costs that the route planner minimises
//  (lib/maze/Cost.h): the estimated time of a run.
//  docs/architecture/decisions/0035-cost-the-route-by-estimated-time.md
// ============================================================================

#pragma once

#include <stdint.h>

// ---- Route time ------------------------------------------ <<TBD CALIBRATION>> --
// What the fast run takes, since it is the run that is timed (ADR 0038). A straight of k tiles is a
// trapezoid at its speed and what it reaches speeding up and braking. A corner rolled as an arc
// costs about 0.1-0.2 s over the straight through its tile (the fast run's logs of 2026-12-09); the
// turn is priced above that, so that of two routes as quick the one with fewer arcs is taken: each
// is a chance to touch a wall. A half turn is only ever made at a start. [ESTIMATE]
constexpr float ROUTE_SPEED_MM_S = 600.0f;
constexpr float ROUTE_ACCEL_MM_S2 = 5000.0f;
constexpr uint16_t ROUTE_TURN_90_MS = 400;
constexpr uint16_t ROUTE_TURN_180_MS = 800;
constexpr uint16_t ROUTE_TICK_MS = 10; // the planner's unit of time
