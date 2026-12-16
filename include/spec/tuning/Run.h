// ============================================================================
//  spec/tuning/Run.h  --  the parts a run covers.
// ============================================================================

#pragma once

#include <stdint.h>

// ---- The parts of a run ----------------------------------------- [TUNED] --
// The run is cut into these, in course order (mission/Parts.h says what each one is and which can
// be started alone or is refused).
enum class Part : uint8_t { AExplore, AProve, AExit, Line, BEntry, BExplore, BProve };
constexpr uint8_t PART_COUNT = 7;

// The parts this build runs. The competition runs the whole course; to test, set a shorter
// stretch (table: README.md). An unrunnable selection is refused (BadConfig).
constexpr Part RUN_PART_FIRST = Part::AExplore;
constexpr Part RUN_PART_LAST = Part::BProve;
static_assert(static_cast<uint8_t>(RUN_PART_FIRST) <= static_cast<uint8_t>(RUN_PART_LAST),
              "RUN_PART_LAST comes before RUN_PART_FIRST");
