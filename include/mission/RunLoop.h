// ============================================================================
// RunLoop.h  --  one control tick of a run: sensors in, drive command out, plus the map saves
// and what the panel shows. No hardware, no Arduino.h. docs/architecture/modules/run_loop.md
// ============================================================================

#pragma once

#include "core/RobotState.h"
#include "mission/KeptRun.h"
#include "mission/MissionManager.h"
#include "mission/RunSave.h"
#include "motion/DriveCommand.h"
#include "panel/PanelLeds.h"
#include "panel/PanelMode.h"
#include "sense/Perception.h"

struct RunLoop {
    Perceiver perceiver;
    PerceiveParams perceive;
    Perception perception;
    MissionManager mission;
    MissionParams params;
    RunSave save;                            // nothing is saved until runLoopSetStore()
    PartRange parts;                         // the parts an exploring run covers
    PanelMode selected = PanelMode::Explore; // what the run is set up for (runLoopSelect)
    bool keptReady = false;                  // the kept maps are in the mission (a speed run)
};

inline void runLoopInit(RunLoop &rl, bool imuPresent, const LineCalibration &lineCal,
                        const PartRange &parts = PartRange{})
{
    perceiverReset(rl.perceiver);
    perceiverSetCalibration(rl.perceiver, lineCal);
    rl.perceive = PerceiveParams{};
    missionReset(rl.mission);
    rl.params = missionParams();
    rl.params.parts = parts;
    rl.parts = parts;
    if (!imuPresent) {
        missionFail(rl.mission, MissionFault::NoImu);
    }
}

// The EEPROM and what it held at boot. Call after runLoopInit().
inline void runLoopSetStore(RunLoop &rl, const EepromPort &port, const StoreStatus &st)
{
    runSaveInit(rl.save, port, st);
}

// Set the run up for the panel's mode while it waits to start. Safe and fast load the kept maps;
// without them the run is not ready. The mode also says what may be written: explore overwrites,
// safe saves a corrected map, fast only reads.
inline void runLoopSelect(RunLoop &rl, PanelMode mode)
{
    if (rl.mission.stage != RunStage::WaitStart) {
        return;
    }
    runSaveArm(rl.save, mode == PanelMode::Explore);
    runSaveWriteBack(rl.save, mode == PanelMode::SpeedSafe);
    if (mode == rl.selected) {
        return;
    }
    rl.selected = mode;
    rl.keptReady = false;
    rl.params = missionParams();
    rl.params.parts = rl.parts;
    missionReset(rl.mission);
    if ((mode == PanelMode::SpeedSafe || mode == PanelMode::SpeedFast) &&
        eepromPlugged(rl.save.port) && keptRunRead(rl.mission, rl.save.port)) {
        keptParamsSet(rl.params, mode == PanelMode::SpeedFast);
        rl.keptReady = true;
    }
}

inline PanelMode runLoopPanelMode(const RunLoop &rl, PanelMode mode)
{
    const bool speed = mode == PanelMode::SpeedSafe || mode == PanelMode::SpeedFast;
    return speed && !(rl.selected == mode && rl.keptReady) ? PanelMode::Refused : mode;
}

// One tick. `headingFixDeg` is what to subtract from the gyro heading.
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

// Writes the due save. The robot must be standing still with the motors cut.
inline bool runLoopSave(RunLoop &rl)
{
    return runSaveNow(rl.save, rl.mission);
}

// A map save that did not read back means the run ended badly.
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
