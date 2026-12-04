// ============================================================================
//  Cost.h  --  what a route costs: a straight of k tiles, a pivot turn. Two small tables, so the
//  search is integer-only. The objective is chosen in spec/tuning/RoutePlan.h. No hardware, no
//  Arduino.h - testable under env:native. docs/architecture/modules/maze.md
// ============================================================================

#pragma once

#include <stdint.h>

#include "spec/measurements/Arena.h"
#include "spec/tuning/RoutePlan.h"

namespace maze
{

constexpr uint8_t kMaxRun = 15; // the longest straight: a maze is at most 16 tiles wide

struct CostModel {
    uint16_t straight[kMaxRun + 1]; // [k]: k tiles in a line, from rest to rest
    uint16_t turn[3];               // [1]: a quarter turn, [2]: a half turn
};

namespace detail
{

constexpr float root(float x)
{
    float g = x > 1.0f ? x : 1.0f;
    for (uint8_t i = 0; i < 30; ++i) {
        g = 0.5f * (g + x / g);
    }
    return x > 0.0f ? g : 0.0f;
}

constexpr uint16_t ticks(float ms)
{
    const float t = ms / ROUTE_TICK_MS + 0.5f;
    return static_cast<uint16_t>(t < 1.0f ? 1.0f : t);
}

} // namespace detail

// Every tile costs 1 and turns nothing.
constexpr CostModel tileCountCost()
{
    CostModel m{};
    for (uint8_t k = 1; k <= kMaxRun; ++k) {
        m.straight[k] = k;
    }
    return m;
}

// A tile costs 128 and a turn 1, so a path with fewer tiles always wins (a path of at most 127
// turns, which a 9x9 maze's shortest paths are), and among equal ones the fewest turns.
constexpr CostModel tilesThenTurnsCost()
{
    CostModel m{};
    for (uint8_t k = 1; k <= kMaxRun; ++k) {
        m.straight[k] = static_cast<uint16_t>(128 * k);
    }
    m.turn[1] = 1;
    m.turn[2] = 2;
    return m;
}

// Time in ticks: d/v + v/a for a straight long enough to reach `speed`, else 2 sqrt(d/a).
constexpr CostModel timeCost(float pitchMm, float speed, float accel, uint16_t turn90Ms,
                             uint16_t turn180Ms)
{
    CostModel m{};
    for (uint8_t k = 1; k <= kMaxRun; ++k) {
        const float d = pitchMm * k;
        const float s =
            d >= speed * speed / accel ? d / speed + speed / accel : 2.0f * detail::root(d / accel);
        m.straight[k] = detail::ticks(s * 1000.0f);
    }
    m.turn[1] = detail::ticks(turn90Ms);
    m.turn[2] = detail::ticks(turn180Ms);
    return m;
}

constexpr CostModel routeCostModel(RouteCost which)
{
    switch (which) {
        case RouteCost::TilesThenTurns:
            return tilesThenTurnsCost();
        case RouteCost::Time:
            return timeCost(TILE_PITCH_MM, ROUTE_SPEED_MM_S, ROUTE_ACCEL_MM_S2, ROUTE_TURN_90_MS,
                            ROUTE_TURN_180_MS);
        case RouteCost::TileCount:
            break;
    }
    return tileCountCost();
}

// What the firmware plans by.
inline constexpr CostModel kRouteCost = routeCostModel(ROUTE_COST);

// A search needs every straight to cost something and more the longer it is, a run to cost no more
// than its parts (a route splits into maximal runs), and a half turn no more than two quarter
// turns.
constexpr bool valid(const CostModel &m)
{
    for (uint8_t k = 1; k <= kMaxRun; ++k) {
        if (m.straight[k] == 0 || m.straight[k] <= m.straight[k - 1]) {
            return false;
        }
        for (uint8_t j = 1; j < k; ++j) {
            if (m.straight[k] > m.straight[j] + m.straight[k - j]) {
                return false;
            }
        }
    }
    return m.turn[2] <= 2 * m.turn[1];
}

static_assert(valid(tileCountCost()) && valid(tilesThenTurnsCost()),
              "a cost model must be valid()");
static_assert(valid(kRouteCost), "the route cost in spec/tuning/RoutePlan.h is not usable");

} // namespace maze
