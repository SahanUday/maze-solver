// ============================================================================
//  eeprom_avr.h  --  the ATmega2560's EEPROM as an EepromPort (store/EepromPort.h).
//
//  Non-critical glue (ADR 0001): avr-libc's byte functions. eeprom_write_byte() waits for the
//  write before it, starts this one with interrupts held off for the two-instruction unlock, and
//  returns without waiting for it; eeprom_is_ready() says when it has finished. Header-only, so
//  the bench firmware can include it without a .cpp of its own.
// ============================================================================

#pragma once

#include <avr/eeprom.h>
#include <stdint.h>

#include "spec/fixed/Hardware.h"
#include "store/EepromPort.h"

// The spec's size is the chip's: the layout's static_asserts are only as good as this number.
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
