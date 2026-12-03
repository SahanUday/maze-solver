// ============================================================================
//  store/EepromPort.h  --  the EEPROM as the store sees it: read a byte, start writing one, and
//  whether the last write has finished. Pure logic, no Arduino.h.
//
//  A caller plugs in the functions with its own context pointer, as FinishSource.h does (a plain
//  function pointer: no virtual call, nothing to pay on the AVR). The robot's are in
//  src/app/eeprom_avr.h; the host tests plug in a fake (test/support/FakeEeprom.h).
//
//  A byte takes about 3.4 ms to write, so every save waits for the chip: the robot is standing
//  still for it (RunSave.h). `idle`, if set, is called over and over while a save waits, so the
//  caller can keep the LEDs going. docs/architecture/modules/storage.md
// ============================================================================

#pragma once

#include <stdint.h>

struct EepromPort {
    uint8_t (*read)(void *ctx, uint16_t addr) = nullptr;
    // Starts a write and returns at once; ready() is false until it has finished.
    void (*write)(void *ctx, uint16_t addr, uint8_t value) = nullptr;
    bool (*ready)(void *ctx) = nullptr;
    void (*idle)(void *ctx) = nullptr; // optional: called while waiting for a write
    void *ctx = nullptr;
};

inline bool eepromPlugged(const EepromPort &p)
{
    return p.read != nullptr && p.write != nullptr && p.ready != nullptr;
}

// Waits for the last write.
inline void eepromWaitReady(const EepromPort &p)
{
    while (!p.ready(p.ctx)) {
        if (p.idle != nullptr) {
            p.idle(p.ctx);
        }
    }
}

// Writes `value` unless the byte already holds it (a write wears the cell), waiting as needed.
// True if it started a write.
inline bool eepromUpdate(const EepromPort &p, uint16_t addr, uint8_t value)
{
    eepromWaitReady(p);
    if (p.read(p.ctx, addr) == value) {
        return false;
    }
    p.write(p.ctx, addr, value);
    return true;
}
