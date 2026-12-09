// ============================================================================
//  spec/tuning/CellExplorer.h  --  how the explorer senses a cell and how often it retries
//  (mission/CellExplorer.h).
// ============================================================================

#pragma once

#include <stdint.h>

// ---- Section A mission ------------------------------------- [HOST MODEL] --
// How long the robot stands and reads a cell's walls before it decides (a few refreshes of each
// sensor: 4 at 60 ms), and how often a doubtful reading is tried again before it is acted on.
constexpr uint16_t SECTION_A_SENSE_MS = 250;
constexpr uint8_t SECTION_A_FRONT_TRIES = 4; // senses of an unheard front: then it is a wall
constexpr uint8_t SECTION_A_RESCANS = 3;     // map forgotten and explored again (Maze.h)
constexpr uint8_t SECTION_A_RESUMES = 3;     // stops no wall explains, carried on to the centre
constexpr uint8_t SECTION_A_TURN_RETRIES = 3;
// A pivot that jams has a corner against a wall. Before each retry the robot creeps this far along
// the heading it has reached: part way round, a rear corner (110 mm from the axle, the farthest
// point) presses on the wall behind or on the side away from the turn, and forward moves it off
// both. On the last retry it backs twice as far instead, for a front corner (96-99 mm). Not a cure:
// a robot that stopped well off the centre still jams (a host simulation freed ~20 mm, not 24).
constexpr float SECTION_A_TURN_FREE_MM = 15.0f;
constexpr uint8_t SECTION_A_MAX_BLOCKED = 20; // blocked steps in a run before it gives up
// A step that makes no progress (a stiction stop short of its target) this close to the target,
// standing still, is taken as arrived instead of a fault.
constexpr float SECTION_A_STUCK_ACCEPT_MM = 20.0f;

// ---- Dead ends -------------------------------------------------- [DESIGN] --
// Where the way on from a tile the robot drove into is straight back (a dead end, or a tile whose
// other ways are all explored), reverse instead of turning round: a half turn swings the tail past
// the walls, and it hit one on the practice maze. false = always turn round.
// docs/architecture/decisions/0025-back-out-of-a-dead-end.md
constexpr bool SECTION_A_BACK_OUT = true;
// The most tiles reversed in a row; after that the robot turns round where it is. No limit: it
// reverses as far as the move that drove in covered, back to where that move began. Set it lower
// (1) if the wheels slip on the way in: that error grows with every tile reversed.
constexpr uint8_t SECTION_A_BACK_OUT_MAX_TILES = UINT8_MAX;

// ---- Section A's proof ------------------------------------------ [DESIGN] --
// AProve, and AExit's way back to the marker, never enter the start tile: the rules (p.5) abort the
// attempt when the robot re-enters START before the finish, and how an aborted attempt counts
// toward the three trials is not settled. A look that lies only behind the start tile is not made,
// and the path to the marker may end unproved (stored as proved length 0). false = it crosses the
// start tile when it must, and proves everything it can reach.
// docs/architecture/decisions/0032-prove-section-a-and-stop-on-the-marker-tile.md, 0033
constexpr bool SECTION_A_PROVE_KEEPS_OUT_OF_START = true;
