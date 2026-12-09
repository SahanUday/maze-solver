// ============================================================================
//  test_quadrature.cpp  --  quadratureDelta() decode tests. No hardware needed.
// ============================================================================

#include <unity.h>

#include "sense/Quadrature.h"

// Every transition. A state is (B << 1) | A and A leads going forward: 00 -> 01 -> 11 -> 10.
// No change counts nothing, and neither does a jump of two states, whose direction is unknown.
static void test_every_transition()
{
    const int8_t want[4][4] = {
        // to 00, 01, 10, 11
        {0, +1, -1, 0}, // from 00
        {-1, 0, 0, +1}, // from 01
        {+1, 0, 0, -1}, // from 10
        {0, -1, +1, 0}, // from 11
    };
    for (uint8_t from = 0; from < 4; ++from) {
        for (uint8_t to = 0; to < 4; ++to) {
            TEST_ASSERT_EQUAL_INT8(want[from][to], quadratureDelta(from, to));
        }
    }
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_every_transition);
    return UNITY_END();
}
