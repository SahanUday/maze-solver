// ============================================================================
//  test_line_view.cpp  --  lineView(): one sweep of the array to where the line is. No hardware.
// ============================================================================

#include <initializer_list>
#include <unity.h>

#include "sense/LineView.h"
#include "spec/fixed/Hardware.h"

constexpr float PITCH = 10.0f;

struct Sweep {
    uint8_t norm[IR_CHANNEL_COUNT] = {0, 0, 0, 0, 0, 0, 0, 0};
    uint8_t mask = 0;
};

static Sweep sweep(uint8_t mask, uint8_t level = 255)
{
    Sweep s;
    s.mask = mask;
    for (uint8_t ch = 0; ch < IR_CHANNEL_COUNT; ++ch) {
        s.norm[ch] = (mask & (1u << ch)) ? level : 0;
    }
    return s;
}

// Channel 0 is D1, the left end unless told otherwise; a line to the left is a positive error. A
// channel that is not usable (dead, or never calibrated) is not believed either way.
static void test_what_a_sweep_shows()
{
    struct Row {
        uint8_t dark;
        uint8_t usable;
        bool d1Right;
        bool onLine;
        bool allBlack;
        bool allWhite;
        float errMm;
        const char *why;
    };
    const Row rows[] = {
        {0b00011000, 0xFF, false, true, false, false, 0.0f, "centred"},
        {0b00000001, 0xFF, false, true, false, false, 35.0f, "left"},
        {0b10000000, 0xFF, false, true, false, false, -35.0f, "right"},
        {0b00000001, 0xFF, true, true, false, false, -35.0f, "D1 on the right"},
        {0xFF, 0xFF, false, false, true, false, 0.0f, "the floor"},
        {0x00, 0xFF, false, false, false, true, 0.0f, "all white"},
        {0b01111111, 0b01111111, false, false, true, false, 0.0f, "floor, one channel dead"},
        {0b10000000, 0b01111111, false, false, false, true, 0.0f, "dark only on the dead one"},
    };
    for (const Row &row : rows) {
        const Sweep s = sweep(row.dark);
        const LineView v = lineView(s.norm, s.mask, row.usable, PITCH, row.d1Right);
        TEST_ASSERT_TRUE_MESSAGE(v.valid, row.why);
        TEST_ASSERT_EQUAL_MESSAGE(row.onLine, v.onLine, row.why);
        TEST_ASSERT_EQUAL_MESSAGE(row.allBlack, v.allBlack, row.why);
        TEST_ASSERT_EQUAL_MESSAGE(row.allWhite, v.allWhite, row.why);
        if (!row.allBlack) { // on the floor there is no line to be off
            TEST_ASSERT_FLOAT_WITHIN_MESSAGE(1e-3f, row.errMm, v.errMm, row.why);
        }
    }
}

static void test_centroid_weights_by_darkness()
{
    Sweep s = sweep(0b00011000);
    s.norm[3] = 255; // position +5
    s.norm[4] = 85;  // position -5
    const LineView v = lineView(s.norm, s.mask, 0xFF, PITCH);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.5f, v.errMm); // (255*5 - 85*5) / 340
}

static void test_no_usable_channels_reports_nothing()
{
    // A missing calibration is not "the floor" and not "a white tile": no data at all.
    for (uint8_t mask : {0xFF, 0x00, 0x18}) {
        const Sweep s = sweep(mask);
        const LineView v = lineView(s.norm, s.mask, 0x00, PITCH);
        TEST_ASSERT_FALSE(v.valid);
        TEST_ASSERT_FALSE(v.allBlack);
        TEST_ASSERT_FALSE(v.allWhite);
        TEST_ASSERT_FALSE(v.onLine);
        TEST_ASSERT_EQUAL_FLOAT(0.0f, v.errMm);
    }
}

static void test_one_usable_channel_is_enough_to_be_valid()
{
    const Sweep s = sweep(0x00);
    TEST_ASSERT_TRUE(lineView(s.norm, s.mask, 0x01, PITCH).valid);
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_what_a_sweep_shows);
    RUN_TEST(test_centroid_weights_by_darkness);
    RUN_TEST(test_no_usable_channels_reports_nothing);
    RUN_TEST(test_one_usable_channel_is_enough_to_be_valid);
    return UNITY_END();
}
