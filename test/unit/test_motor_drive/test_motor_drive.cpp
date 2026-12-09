// ============================================================================
//  test_motor_drive.cpp  --  motorDutyFromCommand() tests. No hardware needed.
// ============================================================================

#include <unity.h>

#include "motion/MotorDrive.h"

static void test_a_command_drives_one_leg_and_is_clamped()
{
    constexpr uint16_t TOP = 500;
    struct Row {
        int16_t command;
        uint16_t rpwm;
        uint16_t lpwm;
    };
    const Row rows[] = {
        {0, 0, 0},       {300, 300, 0},    {-300, 0, 300},
        {32767, TOP, 0}, {-32767, 0, TOP}, {INT16_MIN, 0, TOP}, // has no positive twin
    };
    for (const Row &row : rows) {
        const MotorDuty d = motorDutyFromCommand(row.command, TOP);
        TEST_ASSERT_EQUAL_UINT16(row.rpwm, d.rpwm);
        TEST_ASSERT_EQUAL_UINT16(row.lpwm, d.lpwm);
    }
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_a_command_drives_one_leg_and_is_clamped);
    return UNITY_END();
}
