// ============================================================================
//  line_cal_store.h  --  the IR line calibration, kept in EEPROM between power-ups.
//
//  Lighting on the day is not the lighting in the lab, and the robot cannot be
//  reprogrammed at the arena, so the calibration is kept in EEPROM and read back on
//  every start. It lives in the store's layout (store/MapStore.h, ADR 0030); this is
//  the calibration's own way in, for main.cpp and the bench firmware.
// ============================================================================

#pragma once

#include "sense/LineSense.h"

// False if nothing valid is stored: never written, damaged, or no channel usable. A calibration
// found only in the record kept before the layout is moved into it, and that record retired;
// `migrated` (if given) says the move was made and read back.
bool lineCalLoad(LineCalibration &cal, bool *migrated = nullptr);

// Waits for every byte (about 0.2 s): not while the robot moves. True if it reads back the same;
// the old record, if any, is then retired.
bool lineCalSave(const LineCalibration &cal);
