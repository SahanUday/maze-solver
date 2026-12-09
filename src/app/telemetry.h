// ============================================================================
//  telemetry.h  --  what the robot prints over serial while it runs, so a run can be read
//  afterwards. Integers only (no float printing).
//  docs/architecture/modules/run_loop.md
// ============================================================================

#pragma once

#include "core/RobotState.h"
#include "mission/RunLoop.h"
#include "motion/DriveCommand.h"
#include "store/RunTrace.h"

// Once per tick, after the mission has stepped: the status line every RUN_LOG_EVERY_MS while the
// run is going, a line whenever the mission's phase changes, and each section's map once.
void telemetryTick(const RunLoop &run, const RobotState &state, const DriveCommand &cmd);

// A map save is about to wait for the EEPROM, and it has ended: how long it took and how many bytes
// it had to write (the save time is a robot measurement, #54).
void telemetrySaveBegin();
void telemetrySaveEnd(const RunLoop &run, uint32_t elapsedMs);

// The record of the run in the EEPROM (store/RunTrace.h), for a run made with no cable. Once per
// tick: begins when the run starts, puts a sample every TRACE_EVERY_MM of odometer (every
// TRACE_IDLE_MS while it does not move) until it ends (a last one at the end), and starts the next
// byte's write. Never waits for the chip.
void telemetryTrace(RunTrace &rt, const RunLoop &run, const RobotState &state);

// At boot: the record the last run left, as `trace,` lines, or `trace: none`.
void telemetryTraceDump(const EepromPort &port);
