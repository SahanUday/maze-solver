// ============================================================================
//  test_scheduler.cpp  --  tickDue() timing tests. No hardware needed.
// ============================================================================

#include <unity.h>

#include "core/Scheduler.h"

// The next tick is counted from the last target, so the period does not drift with jitter; more
// than a period behind, it starts again from now instead of firing a burst.
static void test_a_tick_is_due_on_time_without_drift_or_bursts()
{
    static const struct {
        uint32_t nextMs, nowMs;
        bool due;
        uint32_t thenMs;
        const char *why;
    } rows[] = {{100, 99, false, 100, "not yet"},
                {100, 100, true, 110, "exactly due"},
                {100, 103, true, 110, "late by jitter"},
                {100, 125, true, 125, "far behind"},
                {0xFFFFFFF0u, 5, true, 5, "millis() wrapped"}};
    for (const auto &row : rows) {
        uint32_t nextMs = row.nextMs;
        TEST_ASSERT_EQUAL_MESSAGE(row.due, tickDue(row.nowMs, nextMs, 10), row.why);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(row.thenMs, nextMs, row.why);
    }
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_a_tick_is_due_on_time_without_drift_or_bursts);
    return UNITY_END();
}
