// ============================================================================
//  test_mission_done.cpp  --  what the mission manager does once the run is over. No hardware
//  needed.
// ============================================================================

#include <initializer_list>
#include <unity.h>

#include "mission/MissionManager.h"

void setUp(void) {}
void tearDown(void) {}

// A run that has ended holds the wheels with the drivers enabled, but where the robot stands: a
// robot picked up and turned by hand (to place it for the next trial) is not turned back by its
// wheels, which would spin in the air (2026-12-07, on the robot).
static void test_a_finished_run_does_not_drive_a_robot_that_is_turned_by_hand()
{
    MissionManager ms;
    missionReset(ms);
    ms.stage = RunStage::Done;
    ms.part = Part::BExplore; // a part with a map: its heading used to be the target
    const MissionParams p = missionParams();

    Perception pc;
    pc.motion.headingDeg = 0.0f;
    for (int i = 0; i < 20; ++i) {
        missionStep(ms, p, pc);
    }
    for (const float headingDeg : {35.0f, 120.0f, -170.0f, 90.0f}) {
        pc.motion.headingDeg = headingDeg; // turned by hand
        pc.motion.distMm += 60.0f;         // and carried
        DriveCommand last;
        for (int i = 0; i < 100; ++i) {
            last = missionStep(ms, p, pc);
        }
        TEST_ASSERT_TRUE(last.enable); // still held
        TEST_ASSERT_EQUAL_INT(0, last.left);
        TEST_ASSERT_EQUAL_INT(0, last.right);
    }
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_a_finished_run_does_not_drive_a_robot_that_is_turned_by_hand);
    return UNITY_END();
}
