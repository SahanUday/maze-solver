// A fake 4 KB EEPROM behind store/EepromPort.h, blank (0xFF). Can cut power, drop writes to one
// address or stay busy, and counts accesses.
#pragma once

#include <stdint.h>

#include "spec/fixed/Hardware.h"
#include "store/EepromPort.h"

struct FakeEeprom {
    uint8_t mem[EEPROM_BYTES];
    long writesLeft = -1;    // writes until the power is cut; -1 = never
    long lostAddr = -1;      // writes to this address are lost ...
    uint32_t lostWrites = 0; // ... this many of them
    uint8_t busyCalls = 0;   // calls to ready() that say "busy" after each write
    uint8_t busyLeft = 0;
    uint32_t writes = 0;     // writes that reached the memory
    uint32_t writesBusy = 0; // writes started while the last one had not finished (a bug)
    uint32_t readsBusy = 0;  // reads while a write had not finished (a bug)
    uint32_t idles = 0;      // calls to the port's idle hook

    FakeEeprom()
    {
        for (uint16_t i = 0; i < EEPROM_BYTES; ++i) {
            mem[i] = 0xFF;
        }
    }

    static uint8_t read(void *ctx, uint16_t addr)
    {
        FakeEeprom &e = *static_cast<FakeEeprom *>(ctx);
        if (e.busyLeft > 0) {
            ++e.readsBusy;
        }
        return e.mem[addr % EEPROM_BYTES];
    }

    static void write(void *ctx, uint16_t addr, uint8_t value)
    {
        FakeEeprom &e = *static_cast<FakeEeprom *>(ctx);
        if (e.busyLeft > 0) {
            ++e.writesBusy;
        }
        e.busyLeft = e.busyCalls;
        if (e.writesLeft == 0) {
            return; // the power is off
        }
        if (static_cast<long>(addr) == e.lostAddr && e.lostWrites > 0) {
            --e.lostWrites; // the cell did not take it
            return;
        }
        if (e.writesLeft > 0) {
            --e.writesLeft;
        }
        e.mem[addr % EEPROM_BYTES] = value;
        ++e.writes;
    }

    static bool ready(void *ctx)
    {
        FakeEeprom &e = *static_cast<FakeEeprom *>(ctx);
        if (e.busyLeft > 0) {
            --e.busyLeft;
            return false;
        }
        return true;
    }

    static void idle(void *ctx)
    {
        ++static_cast<FakeEeprom *>(ctx)->idles;
    }

    EepromPort port()
    {
        EepromPort p;
        p.read = read;
        p.write = write;
        p.ready = ready;
        p.idle = idle;
        p.ctx = this;
        return p;
    }
};
