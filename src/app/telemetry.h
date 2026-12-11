// ============================================================================
// telemetry.h  --  serial output during a run. Integers only.
// ============================================================================

#pragma once

#include "core/RobotState.h"
#include "mission/RunLoop.h"
#include "motion/DriveCommand.h"
#include "store/RunTrace.h"

// Once per tick: the status line, phase changes and each section's map.
void telemetryTick(const RunLoop &run, const RobotState &state, const DriveCommand &cmd);

// Around a map save: how long it took and how many bytes it wrote.
void telemetrySaveBegin();
void telemetrySaveEnd(const RunLoop &run, uint32_t elapsedMs);

// Once per tick: keep the run's record in the EEPROM (store/RunTrace.h). Never waits for the
// chip.
void telemetryTrace(RunTrace &rt, const RunLoop &run, const RobotState &state);

// At boot: print the last run's record as `trace,` lines.
void telemetryTraceDump(const EepromPort &port);
