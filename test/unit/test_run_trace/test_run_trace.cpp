// ============================================================================
//  test_run_trace.cpp  --  the record of the last run in the EEPROM (store/RunTrace.h).
// ============================================================================

#include <unity.h>

#include "../../support/FakeEeprom.h"
#include "store/RunTrace.h"

void setUp(void) {}
void tearDown(void) {}

static TraceSample sample(uint32_t tMs, uint8_t moves)
{
    TraceSample s;
    s.tMs = tMs;
    s.phase = 8; // the highest phase and fault the mission has
    s.fault = 13;
    s.moves = moves;
    s.distMm = static_cast<uint16_t>(tMs / 3);
    s.speedMmS = 616; // past 508, where 4 mm/s steps stopped
    s.headingDeg = -97;
    s.usFrontMm = 130;
    s.usLeftMm = 0;
    s.usRightMm = 500;
    return s;
}

// A tick: the caller puts a sample when one is due, and the writer drains a byte.
static void drainAll(RunTrace &rt)
{
    for (int i = 0; i < 10000 && runTracePending(rt) > 0; ++i) {
        runTraceDrain(rt);
    }
}

static void test_a_sample_reads_back_as_it_was_put_in_the_units_it_keeps()
{
    FakeEeprom e;
    RunTrace rt;
    runTraceInit(rt, e.port());
    runTraceBegin(rt);
    TEST_ASSERT_TRUE(runTracePut(rt, sample(12340, 7)));
    drainAll(rt);
    uint8_t id = 0;
    uint16_t n = 0, first = 0;
    TEST_ASSERT_TRUE(runTraceRead(e.port(), id, n, first));
    TEST_ASSERT_EQUAL(1, id);
    TEST_ASSERT_EQUAL(1, n);
    const TraceSample g = runTraceGet(e.port(), first, 0);
    TEST_ASSERT_EQUAL_UINT32(12340, g.tMs);
    TEST_ASSERT_EQUAL(8, g.phase);
    TEST_ASSERT_EQUAL(13, g.fault);
    TEST_ASSERT_EQUAL(7, g.moves);
    TEST_ASSERT_EQUAL(4113, g.distMm);
    TEST_ASSERT_EQUAL(616, g.speedMmS);
    TEST_ASSERT_EQUAL(-97, g.headingDeg);
    TEST_ASSERT_EQUAL(128, g.usFrontMm); // 4 mm steps
    TEST_ASSERT_EQUAL(0, g.usLeftMm);
    TEST_ASSERT_EQUAL(500, g.usRightMm);
}

static void test_a_reverse_speed_and_a_large_heading_keep_their_sign()
{
    FakeEeprom e;
    RunTrace rt;
    runTraceInit(rt, e.port());
    runTraceBegin(rt);
    TraceSample s = sample(100, 1);
    s.speedMmS = -200;
    s.headingDeg = 179;
    runTracePut(rt, s);
    drainAll(rt);
    uint8_t id;
    uint16_t n, first;
    runTraceRead(e.port(), id, n, first);
    const TraceSample g = runTraceGet(e.port(), first, 0);
    TEST_ASSERT_EQUAL(-200, g.speedMmS);
    TEST_ASSERT_EQUAL(179, g.headingDeg);
}

static void test_a_new_run_makes_the_samples_of_a_longer_earlier_run_unreadable()
{
    FakeEeprom e;
    {
        RunTrace rt;
        runTraceInit(rt, e.port());
        runTraceBegin(rt);
        for (int i = 0; i < 6; ++i) {
            runTracePut(rt, sample(150u * i, static_cast<uint8_t>(i)));
            drainAll(rt);
        }
    }
    RunTrace rt;
    runTraceInit(rt, e.port());
    runTraceBegin(rt);
    for (int i = 0; i < 2; ++i) {
        runTracePut(rt, sample(150u * i, static_cast<uint8_t>(40 + i)));
        drainAll(rt);
    }
    uint8_t id = 0;
    uint16_t n = 0, first = 0;
    TEST_ASSERT_TRUE(runTraceRead(e.port(), id, n, first));
    TEST_ASSERT_EQUAL(2, id);
    TEST_ASSERT_EQUAL(2, n); // not the 6 of the run before
    TEST_ASSERT_EQUAL(41, runTraceGet(e.port(), first, 1).moves);
}

static void test_the_writer_never_waits_for_the_chip_and_starts_one_write_a_tick()
{
    FakeEeprom e;
    e.busyCalls = 3; // the chip is busy for three checks after each write
    RunTrace rt;
    runTraceInit(rt, e.port());
    runTraceBegin(rt);
    runTracePut(rt, sample(0, 1));
    const long before = static_cast<long>(e.writes);
    runTraceDrain(rt);
    TEST_ASSERT_EQUAL(before + 1, static_cast<long>(e.writes));
    runTraceDrain(rt); // still busy: nothing started
    TEST_ASSERT_EQUAL(before + 1, static_cast<long>(e.writes));
    TEST_ASSERT_EQUAL_UINT32(0, e.writesBusy);
    TEST_ASSERT_EQUAL_UINT32(0, e.readsBusy);
}

static void test_a_sample_that_finds_the_queue_full_is_dropped_and_counted()
{
    FakeEeprom e;
    RunTrace rt;
    runTraceInit(rt, e.port());
    runTraceBegin(rt); // 4 header bytes queued, nothing drained
    TEST_ASSERT_TRUE(runTracePut(rt, sample(0, 1)));
    TEST_ASSERT_TRUE(runTracePut(rt, sample(150, 2)));
    TEST_ASSERT_FALSE(runTracePut(rt, sample(300, 3)));
    TEST_ASSERT_EQUAL(1, rt.dropped);
    TEST_ASSERT_EQUAL(2, rt.records);
}

static void test_a_full_region_keeps_the_last_samples_and_leaves_the_maps()
{
    FakeEeprom e;
    for (uint16_t a = 0; a < STORE_END; ++a) {
        e.mem[a] = static_cast<uint8_t>(a * 5);
    }
    RunTrace rt;
    runTraceInit(rt, e.port());
    runTraceBegin(rt);
    for (uint16_t i = 0; i < TRACE_RECORDS_MAX + 10; ++i) {
        runTracePut(rt, sample(10u * i, 1));
        drainAll(rt);
    }
    uint8_t id;
    uint16_t n, first;
    TEST_ASSERT_TRUE(runTraceRead(e.port(), id, n, first));
    TEST_ASSERT_EQUAL(TRACE_RECORDS_MAX, n);
    TEST_ASSERT_EQUAL_UINT32(100, runTraceGet(e.port(), first, 0).tMs);
    TEST_ASSERT_EQUAL_UINT32(10u * (TRACE_RECORDS_MAX + 9),
                             runTraceGet(e.port(), first, n - 1).tMs);
    for (uint16_t a = 0; a < STORE_END; ++a) {
        TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(a * 5), e.mem[a]);
    }
}

static void test_blank_or_foreign_memory_reads_as_no_trace()
{
    FakeEeprom e;
    uint8_t id;
    uint16_t n, first;
    TEST_ASSERT_FALSE(runTraceRead(e.port(), id, n, first));
}

static void test_bytes_that_already_hold_their_value_are_not_written()
{
    FakeEeprom e;
    RunTrace rt;
    runTraceInit(rt, e.port());
    runTraceBegin(rt);
    runTracePut(rt, sample(0, 1));
    drainAll(rt);
    const uint32_t first = e.writes;
    RunTrace again;
    runTraceInit(again, e.port());
    again.runId = 0;
    runTraceBegin(again); // run id 2: only the id byte differs in the header
    runTracePut(again, sample(0, 1));
    drainAll(again);
    TEST_ASSERT_TRUE(e.writes - first < 8); // not all 15 bytes
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_a_sample_reads_back_as_it_was_put_in_the_units_it_keeps);
    RUN_TEST(test_a_reverse_speed_and_a_large_heading_keep_their_sign);
    RUN_TEST(test_a_new_run_makes_the_samples_of_a_longer_earlier_run_unreadable);
    RUN_TEST(test_the_writer_never_waits_for_the_chip_and_starts_one_write_a_tick);
    RUN_TEST(test_a_sample_that_finds_the_queue_full_is_dropped_and_counted);
    RUN_TEST(test_a_full_region_keeps_the_last_samples_and_leaves_the_maps);
    RUN_TEST(test_blank_or_foreign_memory_reads_as_no_trace);
    RUN_TEST(test_bytes_that_already_hold_their_value_are_not_written);
    return UNITY_END();
}
