// ============================================================================
//  spec/tuning/RoutePlan.h  --  what the route planner minimises (lib/maze/Cost.h), and the robot's
//  motion costs for the time model.
//  docs/architecture/decisions/0035-cost-the-route-by-a-model-chosen-in-the-spec.md
// ============================================================================

#pragma once

#include <stdint.h>

// ---- Objective -------------------------------------------------- [DESIGN] --
//   TileCount        every tile costs 1, turns are free: the fewest tiles, ties arbitrary
//   TilesThenTurns   the fewest tiles, then the fewest turns
//   Time             the estimated time of the run: the fastest, whatever the tile count
// TileCount until the Time constants below are measured (#54): the proof is sound for every
// objective, but only a measured one makes the route the fastest on the robot.
enum class RouteCost : uint8_t { TileCount, TilesThenTurns, Time };
constexpr RouteCost ROUTE_COST = RouteCost::TileCount;

// ---- Time model ------------------------------------------ <<TBD CALIBRATION>> --
// A straight of k tiles starts and ends at rest (a trapezoid speed profile); a turn is a pivot.
// Stand-ins until the robot tests (#54) measure the fast level: the design document's 300 mm/s
// target, the explorer's slip-free acceleration (tuning/Motion.h), and turn times from the 40
// logged turns (1.3-2.7 s, settle included).
constexpr float ROUTE_SPEED_MM_S = 300.0f;
constexpr float ROUTE_ACCEL_MM_S2 = 500.0f;
constexpr uint16_t ROUTE_TURN_90_MS = 1500;
constexpr uint16_t ROUTE_TURN_180_MS = 2700;
constexpr uint16_t ROUTE_TICK_MS = 10; // the planner's unit of time
