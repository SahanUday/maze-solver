// ============================================================================
//  line_cal_store.cpp  --  see line_cal_store.h.
// ============================================================================

#include "line_cal_store.h"

#include "app/eeprom_avr.h"
#include "store/MapStore.h"

bool lineCalLoad(LineCalibration &cal, bool *migrated)
{
    bool moved = false;
    const bool ok = storeLoadCalibration(eepromAvrPort(), cal, moved);
    if (migrated != nullptr) {
        *migrated = moved;
    }
    return ok;
}

bool lineCalSave(const LineCalibration &cal)
{
    return storeSaveCalibrationBlocking(eepromAvrPort(), cal);
}
