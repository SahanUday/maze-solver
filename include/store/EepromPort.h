// ============================================================================
// store/EepromPort.h  --  the EEPROM as the store sees it, plugged in as function pointers. The
// robot's are in src/app/eeprom_avr.h, the tests' in test/support/FakeEeprom.h.
//
// A byte takes about 3.4 ms to write and a save waits for it; `idle`, if set, is called while it
// waits so the LEDs keep going.
// ============================================================================

#pragma once

#include <stdint.h>

struct EepromPort {
    uint8_t (*read)(void *ctx, uint16_t addr) = nullptr;
    // Starts a write; ready() is false until it has finished.
    void (*write)(void *ctx, uint16_t addr, uint8_t value) = nullptr;
    bool (*ready)(void *ctx) = nullptr;
    void (*idle)(void *ctx) = nullptr; // optional: called while waiting for a write
    void *ctx = nullptr;
};

inline bool eepromPlugged(const EepromPort &p)
{
    return p.read != nullptr && p.write != nullptr && p.ready != nullptr;
}

inline void eepromWaitReady(const EepromPort &p)
{
    while (!p.ready(p.ctx)) {
        if (p.idle != nullptr) {
            p.idle(p.ctx);
        }
    }
}

// Writes unless the byte already holds `value` (wear). True if it started a write.
inline bool eepromUpdate(const EepromPort &p, uint16_t addr, uint8_t value)
{
    eepromWaitReady(p);
    if (p.read(p.ctx, addr) == value) {
        return false;
    }
    p.write(p.ctx, addr, value);
    return true;
}
