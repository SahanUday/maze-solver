// ============================================================================
// line_cal_store.h  --  the IR line calibration in EEPROM (the robot cannot be reprogrammed at
// the arena), for main.cpp and the bench. ADR 0030.
// ============================================================================

#pragma once

#include "sense/LineSense.h"

// False if nothing valid is stored. An old record is moved into the layout first (`migrated`).
bool lineCalLoad(LineCalibration &cal, bool *migrated = nullptr);

// Blocks ~0.2 s: robot still. True if it reads back.
bool lineCalSave(const LineCalibration &cal);
