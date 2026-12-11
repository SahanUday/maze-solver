// ============================================================================
//  test_motion_profile.cpp  --  profileStep() tests. No hardware needed.
// ============================================================================

#include <initializer_list>
#include <unity.h>

#include "motion/MotionProfile.h"

constexpr float DT = 0.01f;

// Run a whole move; returns the distance covered and leaves the final speed in `v`.
static float run(float target, float vMax, float accel, float vEnd, float &v, int maxTicks = 5000)
{
    float pos = 0.0f;
    for (int i = 0; i < maxTicks; ++i) {
        v = profileStep(v, target - pos, vMax, accel, vEnd, DT);
        pos += v * DT;
        if (vEnd == 0.0f && v == 0.0f) {
            break;
        }
    }
    return pos;
}

// One tick: the speed moves toward what is asked by no more than accel * dt up, decel * dt down
// (decel 0: accel).
static void test_one_tick_of_the_profile()
{
    struct Row {
        float v;
        float remaining;
        float vMax;
        float accel;
        float vEnd;
        float want;
        const char *why;
        float decel;
    };
    const Row rows[] = {
        {0, 1000, 500, 1000, 0, 10, "speeds up", 0},
        {200, 250, 200, 1000, 200, 200, "passes through", 0},
        {-50, 100, 300, 1000, 0, -40, "going the wrong way brakes first", 0},
        {300, 1e9f, 0, 1500, 0, 285, "a stop is a ramp", 0},
        {0, 1000, 100, 1e6f, 500, 100, "the end speed is held to the cap", 0},
        {0, 500, 300, 0, 0, 0, "no acceleration", 0},
        {0, 100, -5, 1000, -5, 0, "negative limits are zero", 0},
        {0, 1000, 500, 1500, 0, 15, "speeds up at accel, not decel", 1000},
        {500, 100, 600, 1500, 0, 490, "brakes where decel needs to, at decel", 1000},
        {500, 100, 600, 1500, 0, 515, "at accel the same stop is still far off", 0},
    };
    for (const Row &r : rows) {
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(
            1e-3f, r.want, profileStep(r.v, r.remaining, r.vMax, r.accel, r.vEnd, DT, r.decel),
            r.why);
    }
    const float v = profileStep(300.0f, 10.0f, 300.0f, 1000.0f, 100.0f, DT);
    TEST_ASSERT_TRUE_MESSAGE(v < 300.0f && v >= 100.0f, "brakes toward a moving end");
}

static void test_a_move_ends_on_its_target()
{
    for (const float target : {250.0f, 20.0f, -100.0f}) { // long, never reaching the cap, back
        float v = 0.0f;
        const float pos = run(target, 300.0f, 1000.0f, 0.0f, v);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, v);
        TEST_ASSERT_FLOAT_WITHIN(2.0f, target, pos);
    }
}

static void test_cruises_at_the_cap()
{
    float v = 0.0f;
    for (int i = 0; i < 200; ++i) {
        v = profileStep(v, 10000.0f, 300.0f, 1000.0f, 0.0f, DT);
    }
    TEST_ASSERT_EQUAL_FLOAT(300.0f, v);
}

// Every stop near its target finishes within 0.1 mm despite rounding, within the accel limit.
static void test_a_stop_near_the_target_always_finishes()
{
    const float dtS = 0.01f;
    for (const float accel : {300.0f, 400.0f, 500.0f, 650.0f, 700.0f, 800.0f, 1000.0f}) {
        for (const float target : {100.0f, 12000.7f, 26666.2f, 40000.1f}) {
            for (int k = -300; k <= 300; ++k) {
                for (const float sign : {-1.0f, 1.0f}) {
                    float ref = target + static_cast<float>(k) * 0.0013f;
                    float v = sign * accel * dtS;
                    for (int t = 0; t < 300; ++t) { // 3 s: far longer than any stop from here
                        const float last = v;
                        v = profileStep(v, target - ref, 200.0f, accel, 0.0f, dtS);
                        TEST_ASSERT_FLOAT_WITHIN(1.001f * accel * dtS, last, v);
                        ref += v * dtS;
                    }
                    TEST_ASSERT_EQUAL_FLOAT(0.0f, v);
                    TEST_ASSERT_FLOAT_WITHIN(0.1f, target, ref);
                }
            }
        }
    }
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_one_tick_of_the_profile);
    RUN_TEST(test_a_move_ends_on_its_target);
    RUN_TEST(test_cruises_at_the_cap);
    RUN_TEST(test_a_stop_near_the_target_always_finishes);
    return UNITY_END();
}
