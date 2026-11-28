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

// Moves a save on without waiting; main.cpp also calls it between ticks, so the EEPROM is written
// as fast as it takes bytes.
inline void runLoopService(RunLoop &rl)
{
    runSaveService(rl.save);
}

// The run as the panel shows it. While a save is being written the robot has not ended, whatever
// the mission says: no heartbeat means take it, and taking it then would cut the save.
inline PanelRun runLoopPanelRun(const RunLoop &rl, bool counting)
{
    switch (rl.mission.stage) {
        case RunStage::WaitStart:
            return counting ? PanelRun::Countdown : PanelRun::Waiting;
        case RunStage::Running:
            return PanelRun::Running;
        case RunStage::Done:
        case RunStage::Fault:
            break;
    }
    if (runSaveBusy(rl.save)) {
        return PanelRun::Running;
    }
    return rl.mission.stage == RunStage::Done && !runSaveFailed(rl.save) ? PanelRun::EndedOk
                                                                         : PanelRun::EndedBad;
}
