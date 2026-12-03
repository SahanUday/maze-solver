// ============================================================================
//  RunLoop.h  --  one control tick of a run: sensors in, drive command out. No hardware, no
//  Arduino.h - testable under env:native.
//
//  What main.cpp does around the mission, kept here to be testable: RobotState through perceive(),
//  the tick through the mission manager, and its heading correction handed back to the caller; the
//  map saves the run makes due (RunSave.h), and what the panel shows of the run.
//  docs/architecture/modules/run_loop.md
// ============================================================================

#pragma once

#include "core/RobotState.h"
#include "mission/MissionManager.h"
#include "mission/RunSave.h"
#include "motion/DriveCommand.h"
#include "panel/PanelLeds.h"
#include "sense/Perception.h"

struct RunLoop {
    Perceiver perceiver;
    PerceiveParams perceive;
    Perception perception;
    MissionManager mission;
    MissionParams params;
    RunSave save; // nothing is saved until runLoopSetStore()
};

// `lineCal` is the IR array's calibration, or null. Without a usable channel the floor cannot be
// read: the run explores every reachable tile and stops (wallsOnly). `parts`: all by default.
inline void runLoopInit(RunLoop &rl, bool imuPresent, const LineCalibration *lineCal,
                        const PartRange &parts = PartRange{})
{
    perceiverReset(rl.perceiver);
    if (lineCal != nullptr) {
        perceiverSetCalibration(rl.perceiver, *lineCal);
    }
    rl.perceive = PerceiveParams{};
    missionReset(rl.mission);
    rl.params = missionParams();
    rl.params.parts = parts;
    rl.params.wallsOnly = rl.perceiver.usable == 0;
    if (!imuPresent) {
        missionFail(rl.mission, MissionFault::NoImu);
    }
}

// The EEPROM the run saves its maps to, and what it held at boot. Call after runLoopInit().
inline void runLoopSetStore(RunLoop &rl, const EepromPort &port, const StoreStatus &st)
{
    runSaveInit(rl.save, port, st);
}

// One tick. `go` is the operator's start; `headingFixDeg` is what to subtract from the gyro
// heading (headingSet(hd, hd.deg - fix)).
inline DriveCommand runLoopTick(RunLoop &rl, const RobotState &state, bool go, float &headingFixDeg)
{
    perceive(rl.perceiver, state, rl.perceive, rl.perception);
    const DriveCommand cmd = missionTick(rl.mission, rl.params, rl.perception, go);
    headingFixDeg = missionTakeHeadingFix(rl.mission);
    runSaveTick(rl.save, rl.mission);
    return cmd;
}

// A map save is due (RunSave.h): the caller stops the robot and calls runLoopSave().
inline bool runLoopSaveDue(const RunLoop &rl)
{
    return runSaveDue(rl.save);
}

// Makes the save that is due, waiting for the EEPROM. The robot must be standing still, motors cut.
inline bool runLoopSave(RunLoop &rl)
{
    return runSaveNow(rl.save, rl.mission);
}

// The run as the panel shows it. A run that ended with a map save that did not read back ended
// badly: the robot has not got what the next trial needs.
inline PanelRun runLoopPanelRun(const RunLoop &rl, bool counting)
{
    switch (rl.mission.stage) {
        case RunStage::WaitStart:
            return counting ? PanelRun::Countdown : PanelRun::Waiting;
        case RunStage::Running:
            return PanelRun::Running;
        case RunStage::Done:
            return runSaveFailed(rl.save) ? PanelRun::EndedBad : PanelRun::EndedOk;
        case RunStage::Fault:
            break;
    }
    return PanelRun::EndedBad;
}
