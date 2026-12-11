// ============================================================================
// spec/tuning/RoutePlan.h  --  motion costs the route planner minimises (lib/maze/Cost.h,
// decisions/0035).
// ============================================================================

#pragma once

#include <stdint.h>

// ---- Route time ----------------------------------------------- [ESTIMATE] --
// The fast run's figures. A turn is priced above an arc's cost, so fewer corners win a tie.
constexpr float ROUTE_SPEED_MM_S = 600.0f;
constexpr float ROUTE_ACCEL_MM_S2 = 5000.0f;
constexpr uint16_t ROUTE_TURN_90_MS = 400;
constexpr uint16_t ROUTE_TURN_180_MS = 800;
constexpr uint16_t ROUTE_TICK_MS = 10; // the planner's unit of time
