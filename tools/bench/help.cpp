// ============================================================================
//  tools/bench/help.cpp  --  `h` and `p`: the command list and the settings in use.
// ============================================================================

#include "bench.h"
#include "commands.h"
#include "spec/measurements/Robot.h"
#include "spec/tuning/Motion.h"

namespace bench
{

void printHelp()
{
    Serial.println(
        F("# Bench firmware. The motors move only on o, s, t or a; any key stops them."));
    Serial.println(F("# Sensors (motors off):"));
    Serial.println(
        F("#   w               every sensor now, and the slowest tick since the last w"));
    Serial.println(F("#   v [ms]          stream that line every ms (default 100, min 10)"));
    Serial.println(F("#   z               zero the odometer and the encoder counts"));
    Serial.println(F("#   b               re-zero the gyro: hold the robot still for ~2 s"));
    Serial.println(F("#   m [ms] [label]  hold still, measure for ms (default 2000): mean, sd, "
                     "min, max"));
    Serial.println(F("# IR calibration (motors off):"));
    Serial.println(F("#   k               start a capture: slide the array over white AND black"));
    Serial.println(F("#   f               finish it; it is used at once, but not saved"));
    Serial.println(F("#   save            write the finished capture to EEPROM for the mission"));
    Serial.println(F("#   cal             the calibration in use"));
    Serial.println(F("# Start check (#65, motors off):"));
    Serial.println(
        F("#   ck              read this tile's walls and keep them as the map's start"));
    Serial.println(F("#   cc              read again and run the explorer's check against it"));
    Serial.println(F("# Motors (wheels off the floor for o, until you trust it):"));
    Serial.println(F("#   o <L> <R> <ms>  open loop: signed duty per wheel, |duty| <= 799, "
                     "ms <= 3000"));
    Serial.println(F("#   s <mm> [mm/s]   closed-loop straight, signed, |mm| <= 2100"));
    Serial.println(F("#   t <deg>         closed-loop turn in place, CCW positive, |deg| <= 360"));
    Serial.println(F("#   sf <mm> [mm/s]  as s, with the fast run's plan and feedforward"));
    Serial.println(
        F("#   a <mm/s> <r_mm> <deg> [tiles] [ff|d] [mvw]  a corner as the fast run's:"));
    Serial.println(F("#                   from a tile centre, corner `tiles` ahead (2), CCW +."));
    Serial.println(
        F("#                   ff: rolling yaw feedforward. m: arc when the robot is at"));
    Serial.println(
        F("#                   the entry; v: yaw from measured speed; w: by front wall;"));
    Serial.println(F("#                   c: plain circle (no turn-rate ramp)"));
    Serial.println(F("# rq [share]        arcs' turn-rate ramp share (0..0.49)"));
    Serial.println(F("# la [ms]           arcs' look-ahead in time (0 = none)"));
    Serial.println(F("# Gains (motors off):"));
    Serial.println(
        F("#   use e|s|f       s and t run with the explore's, safe run's or fast run's"));
    Serial.println(F("#                   plan and gains (a and sf: always the fast run's)"));
    Serial.println(F("#   g [kpT kdT kiH [kpD kiD]]  the gains of the set in use (a: of the fast"));
    Serial.println(F("#                   run's when `use f`); no numbers: print them"));
    Serial.println(F("# Other: p settings, h help, x stop"));
}

void printSettings()
{
    const MotionControlParams &c = g_params.control;
    const PlanParams &pl = g_params.step.plan;
    Serial.print(F("# imu "));
    Serial.println(g_imuPresent ? F("present") : F("MISSING - no heading, s and t refused"));
    Serial.print(F("# line calibration: "));
    if (!g_calInUse) {
        Serial.println(F("none"));
    } else {
        Serial.println(g_calFromCapture ? F("last capture (not saved unless you typed save)")
                                        : F("loaded from EEPROM"));
    }
    Serial.print(F("# limits: duty "));
    Serial.print(DUTY_CAP);
    Serial.print(F(", open "));
    Serial.print(OPEN_MAX_MS);
    Serial.print(F(" ms, move "));
    Serial.print(MOVE_MAX_MS);
    Serial.print(F(" ms, distance "));
    Serial.print(DIST_CAP_MM, 0);
    Serial.print(F(" mm, front cut "));
    Serial.print(FRONT_CUT_MM);
    Serial.print(F(" mm, push-still "));
    Serial.print(PUSH_DUTY);
    Serial.print(F(" duty for "));
    Serial.print(PUSH_STILL_MS);
    Serial.println(F(" ms"));
    Serial.print(F("# moves use spec/tuning/Motion.h: speed "));
    Serial.print(SEARCH_SPEED_MM_S, 0);
    Serial.print(F(" mm/s, accel "));
    Serial.print(pl.accelMmS2, 0);
    Serial.print(F(", turn "));
    Serial.print(pl.turnRateMaxDps, 0);
    Serial.print(F(" deg/s at "));
    Serial.print(pl.turnAccelDps2, 0);
    Serial.print(F(", kp/ki/kd dist "));
    Serial.print(c.kpDist, 2);
    Serial.print('/');
    Serial.print(c.kiDist, 2);
    Serial.print('/');
    Serial.print(c.kdDist, 2);
    Serial.print(F(", turn "));
    Serial.print(c.kpTurn, 2);
    Serial.print('/');
    Serial.print(c.kiTurn, 2);
    Serial.print('/');
    Serial.print(c.kdTurn, 2);
    Serial.println();
    Serial.print(F("# mm per count "));
    Serial.print(MM_PER_ENCODER_COUNT, 4);
    Serial.print(F(", track "));
    Serial.print(TRACK_WIDTH_MM);
    Serial.print(F(" mm, us offsets F/L/R "));
    Serial.print(US_OFFSET_FRONT_MM);
    Serial.print('/');
    Serial.print(US_OFFSET_LEFT_MM);
    Serial.print('/');
    Serial.println(US_OFFSET_RIGHT_MM);
}

} // namespace bench
