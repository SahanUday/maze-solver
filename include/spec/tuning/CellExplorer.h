// ============================================================================
// spec/tuning/CellExplorer.h  --  cell sensing, retries and back-out (mission/CellExplorer.h).
// ============================================================================

#pragma once

#include <stdint.h>

// ---- Section A mission ------------------------------------- [HOST MODEL] --
// Standing time to read a cell (4 sensor refreshes).
constexpr uint16_t SECTION_A_SENSE_MS = 250;
constexpr uint8_t SECTION_A_FRONT_TRIES = 4; // senses of an unheard front: then it is a wall
constexpr uint8_t SECTION_A_RESCANS = 3;     // map forgotten and explored again (Maze.h)
constexpr uint8_t SECTION_A_RESUMES = 3;     // stops no wall explains, carried on to the centre
constexpr uint8_t SECTION_A_TURN_RETRIES = 3;
// A jammed pivot has a corner on a wall: creep this far before retrying (back twice as far on
// the last retry).
constexpr float SECTION_A_TURN_FREE_MM = 15.0f;
constexpr uint8_t SECTION_A_MAX_BLOCKED = 20; // blocked steps in a run before it gives up
// A finished profile this close to its end has arrived.
constexpr float SECTION_A_STUCK_ACCEPT_MM = 20.0f;

// ---- Dead ends -------------------------------------------------- [DESIGN] --
// Reverse out instead of turning round: a half turn swings the tail into the walls
// (decisions/0025).
constexpr bool SECTION_A_BACK_OUT = true;
// No limit. Set 1 if the wheels slip on the way in.
constexpr uint8_t SECTION_A_BACK_OUT_MAX_TILES = UINT8_MAX;

// ---- Section A's proof ------------------------------------------ [DESIGN] --
// Never enter the start tile while proving (rules p.5 abort the attempt), so the path may end
// unproved. decisions/0032, 0033.
constexpr bool SECTION_A_PROVE_KEEPS_OUT_OF_START = true;
