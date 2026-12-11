// ============================================================================
// Cost.h  --  what a route costs, in ticks of time: straights of k tiles and pivot turns, as two
// tables so the search is integer-only. Constants: spec/tuning/RoutePlan.h.
// docs/architecture/modules/maze.md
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

// d/v + v/a if the straight reaches `speed`, else 2 sqrt(d/a).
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

inline constexpr CostModel kRouteCost = timeCost(TILE_PITCH_MM, ROUTE_SPEED_MM_S, ROUTE_ACCEL_MM_S2,
                                                 ROUTE_TURN_90_MS, ROUTE_TURN_180_MS);

// The search needs: every straight costs something, longer costs more, a run no more than its
// parts, a half turn no more than two quarters.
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

static_assert(valid(kRouteCost), "the route cost in spec/tuning/RoutePlan.h is not usable");

} // namespace maze
