// ============================================================================
// eeprom_avr.h  --  the chip's EEPROM as an EepromPort (store/EepromPort.h), on avr-libc's byte
// functions. Header-only, so the bench firmware can include it.
// ============================================================================

#pragma once

#include <avr/eeprom.h>
#include <stdint.h>

#include "spec/fixed/Hardware.h"
#include "store/EepromPort.h"

// The layout's static_asserts are only as good as this number.
static_assert(EEPROM_BYTES == E2END + 1, "EEPROM_BYTES (spec/fixed/Hardware.h) must be the chip's");

namespace eeprom_avr_detail
{

inline uint8_t read(void *, uint16_t addr)
{
    return eeprom_read_byte(reinterpret_cast<const uint8_t *>(static_cast<uintptr_t>(addr)));
}

inline void write(void *, uint16_t addr, uint8_t value)
{
    eeprom_write_byte(reinterpret_cast<uint8_t *>(static_cast<uintptr_t>(addr)), value);
}

inline bool ready(void *)
{
    return eeprom_is_ready();
}

} // namespace eeprom_avr_detail

inline EepromPort eepromAvrPort()
{
    EepromPort p;
    p.read = eeprom_avr_detail::read;
    p.write = eeprom_avr_detail::write;
    p.ready = eeprom_avr_detail::ready;
    return p;
}
