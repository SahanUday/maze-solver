// ============================================================================
//  tools/bench/drive.cpp  --  the only place the bench writes the motors.
// ============================================================================

#include "bench.h"
#include "commands.h"
#include "hal/motors.h"

namespace bench
{

void drive(int16_t left, int16_t right)
{
    g_dutyL = clampDuty16(left);
    g_dutyR = clampDuty16(right);
    motorSet(Motor::Left, g_dutyL);
    motorSet(Motor::Right, g_dutyR);
}

void motorsStart()
{
    motionControlReset(g_mc);
    drive(0, 0);
    motorsEnable(true);
}

void motorsStop()
{
    drive(0, 0);
    motorsEnable(false);
}

} // namespace bench
