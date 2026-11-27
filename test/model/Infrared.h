// ============================================================================
//  model/Infrared.h  --  what the IR array reads over each kind of floor, in ADC counts, as the
//  host world draws it. Only the simulator reads these. Tags: include/spec/README.md.
// ============================================================================

#pragma once

#include <stdint.h>

#include "spec/fixed/Hardware.h"

namespace model
{

// Counts on D1 to D8: `low` on D1 rising evenly to `high` on D8; `sd` is the 1 sigma of a reading.
struct Level {
    float low;
    float high;
    float sd;

    float on(uint8_t channel) const
    {
        return low + (high - low) * channel / (IR_CHANNEL_COUNT - 1);
    }
};

// ---- Floor levels --------------------------------------------- [MEASURED] --
// Channel means and, where measured, the spread of a reading: the arena's lighting, 2026-10-15
// (PR #40, spec/tuning/FloorPattern.h). The maze floor reads 1009-1020, air 1021-1023.
constexpr Level MAZE_FLOOR{1009.0f, 1016.0f, 3.4f};
constexpr Level AIR{1021.0f, 1023.0f, 0.7f}; // nothing under the array

// ---- Other floors --------------------------------------------- [MEASURED] --
// Same runs; the spread is not known, so it is the maze floor's.
constexpr Level TAPE{1002.0f, 1009.0f, 3.4f};       // black tape on the board
constexpr Level MARKER_WHITE{778.0f, 851.0f, 3.4f}; // the calibration's white
constexpr Level BOARD{830.0f, 880.0f, 3.4f};        // the white board

// ---- Gap ------------------------------------------------ <<TBD HARDWARE>> --
// The gap read 915-1010 on the first real run (PR #40) and 1016-1023 on PR #28's scans; one is
// wrong (#54).
constexpr Level GAP_DARK{915.0f, 1010.0f, 3.4f};

// ---- Finish --------------------------------------------------- [MEASURED] --
// The finish tile's white, driven over at 150 mm/s (2026-11-27, the arena's lighting): channel
// means 753-847 in no order along the array, sd ~20 with the edges in; the span here, with the
// spread inside the white.
constexpr Level FINISH{755.0f, 845.0f, 10.0f};

} // namespace model
