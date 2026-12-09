// Prints a failed test's seed: the test calls seeds::note(), tearDown calls seeds::report().
#pragma once

#include <stdint.h>
#include <unity.h>

namespace seeds
{

struct Noted {
    uint32_t master = 0;
    bool set = false;
};

inline Noted &noted()
{
    static Noted n;
    return n;
}

inline void note(uint32_t master)
{
    noted() = {master, true};
}

inline void report()
{
    if (Unity.CurrentTestFailed && noted().set) {
        UnityPrint(" [seed ");
        UnityPrintNumberUnsigned(noted().master);
        UnityPrint("]");
    }
    noted() = {};
}

} // namespace seeds
