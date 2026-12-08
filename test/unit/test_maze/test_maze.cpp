// ============================================================================
//  test_maze.cpp  --  exploration logic on the host, and a simulator that runs it in the
//  Section A maze of the team's photo from every start.
//
//  Ground truth, 4x4, row 0 at the top, '|' and '-' are interior walls:
//
//        c0  c1  c2  c3
//      +---+---+---+---+
//  r0  | F | . | . | . |      F = the white rectangle
//      +   +---+---+   +      (the outer wall is not drawn)
//  r1  | . . | . . . . |
//      +---+   +---+   +
//  r2  | . | . | . | . |
//      +   +   +   +   +
//  r3  | . | . . . . . |
//
//  Read from the photo of the arena; the edges are in kWallEdges, W1..W7 left to right.
// ============================================================================

#include <initializer_list>
#include <stdint.h>
#include <unity.h>

#include "Maze.h"
#include "Placement.h"
#include "Cost.h"
#include "Proof.h"
#include "spec/fixed/Rules.h"
#include "../../support/MazeGen.h"
#include "../../support/Seed.h"
#include "spec/measurements/Arena.h"

using namespace maze;
using namespace mazegen;

// ---- Ground truth -----------------------------------------------------------------------
constexpr int kN = SECTION_A_SIZE_TILES;
constexpr int kFinishRow = 0;
constexpr int kFinishCol = 0;

struct Edge {
    uint8_t row, col;
    Dir dir; // the wall on this side of (row, col)
};

constexpr Edge kWallEdges[] = {
    {0, 0, Dir::East},  // W1
    {1, 0, Dir::South}, // W2
    {3, 0, Dir::East},  // W3
    {0, 2, Dir::South}, // W4
    {1, 1, Dir::East},  // W5, rows 1 and 2
    {2, 1, Dir::East},  //
    {1, 2, Dir::South}, // W6
    {2, 2, Dir::East},  // W7
};

static bool truthWall(int row, int col, Dir d)
{
    const int r = row + kDRow[static_cast<uint8_t>(d)];
    const int c = col + kDCol[static_cast<uint8_t>(d)];
    if (r < 0 || c < 0 || r >= kN || c >= kN) {
        return true;
    }
    for (const Edge &e : kWallEdges) {
        const bool direct = e.row == row && e.col == col && e.dir == d;
        const bool reverse = e.row == r && e.col == c && e.dir == opposite(d);
        if (direct || reverse) {
            return true;
        }
    }
    return false;
}

// ---- Simulator ---------------------------------------------------------------------------
struct SimResult {
    bool reachedFinish = false;
    bool hitWall = false;
    uint16_t moves = 0;
    uint16_t turns = 0;
    uint16_t startReentries = 0; // times it came back to the start tile before the finish
    bool mapWrong = false;       // a checked edge says something else than the maze
};

struct Sim {
    int row, col;
    Dir heading;
    uint32_t rng;
    uint8_t missPct; // chance that a side sensor hears nothing

    bool miss()
    {
        rng = rng * 1664525u + 1013904223u;
        return ((rng >> 16) % 100) < missPct;
    }
};

// The front is always heard; a side may be silent, and then nothing is recorded for it.
static void observe(Explorer &e, Sim &s)
{
    const bool front = truthWall(s.row, s.col, s.heading);
    const bool leftHeard = !s.miss();
    const bool rightHeard = !s.miss();
    const bool left = truthWall(s.row, s.col, turnLeft(s.heading));
    const bool right = truthWall(s.row, s.col, turnRight(s.heading));
    explorerObserve(e, front, leftHeard && left, rightHeard && right);
    explorerObserveOpen(e, !front, leftHeard && !left, rightHeard && !right);
}

// A checked edge must say what the maze has there, and a wall must be checked. The map's North is
// the start heading, so a map cell is turned by `offset` quarters to reach the maze's.
static bool mapDisagrees(const Explorer &e, int startRow, int startCol, uint8_t offset)
{
    for (uint8_t i = 0; i < kCells; ++i) {
        const int mapRow = i / kSide - kSide / 2;
        const int mapCol = i % kSide - kSide / 2;
        const int row =
            startRow + mapRow * kDRow[(2 + offset) & 3] + mapCol * kDRow[(1 + offset) & 3];
        const int col =
            startCol + mapRow * kDCol[(2 + offset) & 3] + mapCol * kDCol[(1 + offset) & 3];
        const bool inside = row >= 0 && col >= 0 && row < kN && col < kN;
        for (uint8_t d = 0; d < 4; ++d) {
            const Dir dir = static_cast<Dir>(d);
            const bool wall = (e.cell[i] & wallBit(dir)) != 0;
            const bool checked = (e.cell[i] & checkedBit(dir)) != 0;
            if (wall && !checked) {
                return true;
            }
            if (checked && inside &&
                wall != truthWall(row, col, static_cast<Dir>((d + offset) & 3))) {
                return true;
            }
        }
    }
    return false;
}

static SimResult run(int startRow, int startCol, Dir startHeading, uint8_t missPct, uint32_t seed)
{
    Explorer e;
    explorerInit(e);
    Sim s{startRow, startCol, startHeading, seed, missPct};
    SimResult out;
    // The map's North is the start heading; `offset` converts to the truth's.
    const uint8_t offset = static_cast<uint8_t>(startHeading);
    auto toTruth = [offset](Dir mapDir) {
        return static_cast<Dir>((static_cast<uint8_t>(mapDir) + offset) & 3);
    };
    auto finish = [&]() {
        out.mapWrong = mapDisagrees(e, startRow, startCol, offset);
        return out;
    };

    for (uint16_t guard = 0; guard < 2000; ++guard) {
        if (s.row == kFinishRow && s.col == kFinishCol) {
            out.reachedFinish = true;
            return finish();
        }
        s.heading = toTruth(e.heading);
        observe(e, s);
        Dir step;
        if (!explorerPlan(e, step)) {
            return finish();
        }
        if (step != e.heading) {
            explorerFace(e, step);
            s.heading = toTruth(e.heading);
            ++out.turns;
            observe(e, s); // the new front
            continue;
        }
        if (truthWall(s.row, s.col, toTruth(e.heading))) {
            out.hitWall = true;
            return finish();
        }
        if (!explorerAdvance(e)) {
            return finish();
        }
        s.row += kDRow[static_cast<uint8_t>(toTruth(e.heading))];
        s.col += kDCol[static_cast<uint8_t>(toTruth(e.heading))];
        ++out.moves;
        if (s.row == startRow && s.col == startCol) {
            ++out.startReentries;
        }
    }
    return finish();
}

// ---- Unit tests ----------------------------------------------------------------------------
static void test_the_spec_is_native_safe()
{
    TEST_ASSERT_EQUAL(260, TILE_PITCH_MM);
}

static void test_turns()
{
    TEST_ASSERT_EQUAL(static_cast<int>(Dir::East), static_cast<int>(turnRight(Dir::North)));
    TEST_ASSERT_EQUAL(static_cast<int>(Dir::West), static_cast<int>(turnLeft(Dir::North)));
    TEST_ASSERT_EQUAL(static_cast<int>(Dir::North), static_cast<int>(turnRight(Dir::West)));
    TEST_ASSERT_EQUAL(static_cast<int>(Dir::South), static_cast<int>(opposite(Dir::North)));
}

// A wall and an edge heard open are both checked, on both cells that share the edge; only the
// wall is a wall.
static void test_an_edge_looked_at_is_recorded_on_both_sides_of_the_edge()
{
    for (const bool wall : {true, false}) {
        Explorer e;
        explorerInit(e);
        explorerObserve(e, wall, false, false); // the front to the North; the sides not heard
        explorerObserveOpen(e, !wall, false, false);
        uint8_t north = 0;
        TEST_ASSERT_TRUE(Explorer::neighbour(e.pos, Dir::North, north));
        TEST_ASSERT_BITS_HIGH(checkedBit(Dir::North), e.cell[e.pos]);
        TEST_ASSERT_BITS_HIGH(checkedBit(Dir::South), e.cell[north]);
        TEST_ASSERT_EQUAL(wall, (e.cell[e.pos] & wallBit(Dir::North)) != 0);
        TEST_ASSERT_EQUAL(wall, (e.cell[north] & wallBit(Dir::South)) != 0);
        TEST_ASSERT_BITS_LOW(checkedBit(Dir::East) | checkedBit(Dir::West), e.cell[e.pos]);
        TEST_ASSERT_TRUE(explorerVisited(e, e.pos));
        TEST_ASSERT_FALSE(explorerVisited(e, north));
    }
}

static void test_side_walls_follow_the_heading()
{
    Explorer e;
    explorerInit(e);
    explorerFace(e, Dir::East);
    explorerObserve(e, false, true, false); // left of East is North
    TEST_ASSERT_BITS_HIGH(wallBit(Dir::North), e.cell[e.pos]);
    TEST_ASSERT_BITS_LOW(wallBit(Dir::South), e.cell[e.pos]);
}

static void test_a_wall_is_never_erased()
{
    Explorer e;
    explorerInit(e);
    explorerObserve(e, true, false, false);
    explorerObserve(e, false, false, false);
    TEST_ASSERT_BITS_HIGH(wallBit(Dir::North), e.cell[e.pos]);
}

// A start tile kept from an earlier run: a wall North and West, open East, South never looked at
// (the edge behind the robot). The robot stands on it facing North.
template <uint8_t M> static void keptStartTile(ExplorerT<M> &e, bool eastKnown = true)
{
    explorerInit(e);
    markWall(e, e.pos, Dir::North);
    markWall(e, e.pos, Dir::West);
    if (eastKnown) {
        markOpen(e, e.pos, Dir::East);
    }
}

template <uint8_t M> static void checkTheStartTileAgainstAKeptMap()
{
    const EdgeHeard wall{true, true};
    const EdgeHeard open{true, false};
    const EdgeHeard silent{false, false};
    const struct {
        const char *what;
        EdgeHeard front, left, right;
        bool eastKnown;
        Agreement expect;
    } cases[] = {
        {"placed as kept", wall, wall, open, true, Agreement::Agrees},
        {"front heard open, kept a wall", open, wall, open, true, Agreement::Disagrees},
        {"left heard open, kept a wall", wall, open, open, true, Agreement::Disagrees},
        {"right heard a wall, kept open", wall, wall, wall, true, Agreement::Disagrees},
        // Facing East on the same tile, South open: it hears East ahead, North left, South right.
        {"turned a quarter right", open, wall, open, true, Agreement::Disagrees},
        // Facing South: South ahead, East left, West right.
        {"turned round", open, open, wall, true, Agreement::Disagrees},
        {"front silent (dead zone), sides as kept", silent, wall, open, true, Agreement::Agrees},
        {"one side silent, the rest as kept", wall, silent, open, true, Agreement::Agrees},
        {"nothing heard", silent, silent, silent, true, Agreement::NothingCompared},
        {"an edge never looked at is not compared", wall, wall, wall, false, Agreement::Agrees},
        {"only an edge never looked at heard", silent, silent, wall, false,
         Agreement::NothingCompared},
    };
    for (const auto &c : cases) {
        ExplorerT<M> e;
        keptStartTile(e, c.eastKnown);
        TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(c.expect),
                                  static_cast<int>(explorerAgrees(e, c.front, c.left, c.right)),
                                  c.what);
    }

    // Facing another way on the map, the three edges follow the heading: East ahead, North left,
    // South (never looked at) right.
    ExplorerT<M> e;
    keptStartTile(e);
    explorerFace(e, Dir::East);
    TEST_ASSERT_EQUAL(static_cast<int>(Agreement::Agrees),
                      static_cast<int>(explorerAgrees(e, open, wall, wall)));
    TEST_ASSERT_EQUAL(static_cast<int>(Agreement::Disagrees),
                      static_cast<int>(explorerAgrees(e, wall, wall, wall)));
}

// The walls heard standing on the start tile against a map kept from an earlier run (#65): every
// edge both heard and looked at must be as kept, both ways; edges silent or never looked at say
// nothing, and a check that compared nothing does not agree. The same on both sections' maps.
static void test_the_start_tile_is_checked_against_a_kept_map()
{
    checkTheStartTileAgainstAKeptMap<SECTION_A_SIZE_TILES>();
    checkTheStartTileAgainstAKeptMap<SECTION_B_SIZE_TILES>();
}

static void test_plan_goes_straight_when_everything_is_open()
{
    Explorer e;
    explorerInit(e);
    explorerObserve(e, false, false, false);
    Dir step = Dir::South;
    TEST_ASSERT_TRUE(explorerPlan(e, step));
    TEST_ASSERT_EQUAL(static_cast<int>(Dir::North), static_cast<int>(step));
}

static void test_plan_goes_around_a_known_wall()
{
    Explorer e;
    explorerInit(e);
    explorerObserve(e, true, true, false); // North and West closed
    Dir step = Dir::South;
    TEST_ASSERT_TRUE(explorerPlan(e, step));
    TEST_ASSERT_EQUAL(static_cast<int>(Dir::East), static_cast<int>(step)); // right before back
}

static void test_plan_returns_through_visited_cells_to_the_nearest_unvisited()
{
    Explorer e;
    explorerInit(e);
    // A dead end one tile north; the tile beside the start is unexplored.
    explorerObserve(e, false, true, true);
    explorerAdvance(e);
    explorerObserve(e, true, true, true); // dead end one tile north
    Dir step = Dir::North;
    TEST_ASSERT_TRUE(explorerPlan(e, step));
    TEST_ASSERT_EQUAL(static_cast<int>(Dir::South), static_cast<int>(step));
}

static void test_plan_reports_a_sealed_cell()
{
    Explorer e;
    explorerInit(e);
    for (uint8_t i = 0; i < 4; ++i) {
        explorerObserve(e, true, false, false);
        explorerFace(e, turnRight(e.heading));
    }
    Dir step;
    TEST_ASSERT_FALSE(explorerPlan(e, step));
}

static void test_rescan_forgets_the_walls_and_keeps_the_pose()
{
    Explorer e;
    explorerInit(e);
    for (uint8_t i = 0; i < 4; ++i) {
        explorerObserve(e, true, false, false);
        explorerFace(e, turnRight(e.heading));
    }
    Dir step;
    TEST_ASSERT_FALSE(explorerPlan(e, step));
    explorerFace(e, Dir::East);
    explorerRescan(e);
    TEST_ASSERT_EQUAL_UINT8(kStartCell, e.pos);
    TEST_ASSERT_EQUAL(static_cast<int>(Dir::East), static_cast<int>(e.heading));
    TEST_ASSERT_EQUAL_UINT8(0, e.cell[e.pos]); // walls and checked edges are gone
    TEST_ASSERT_FALSE(explorerVisited(e, e.pos));
    explorerObserve(e, false, false, false);
    TEST_ASSERT_TRUE(explorerPlan(e, step));
    TEST_ASSERT_EQUAL(static_cast<int>(Dir::East), static_cast<int>(step));
}

static void test_retreat_undoes_an_advance()
{
    Explorer e;
    explorerInit(e);
    explorerObserve(e, false, false, false);
    explorerFace(e, Dir::East);
    TEST_ASSERT_TRUE(explorerAdvance(e));
    TEST_ASSERT_TRUE(explorerRetreat(e));
    TEST_ASSERT_EQUAL_UINT8(kStartCell, e.pos);
    TEST_ASSERT_EQUAL(static_cast<int>(Dir::East), static_cast<int>(e.heading));
}

static void test_retreat_stops_at_the_map_edge()
{
    Explorer e;
    explorerInit(e);
    e.pos = 0;              // a corner
    e.heading = Dir::South; // back is North, off the map
    TEST_ASSERT_FALSE(explorerRetreat(e));
    TEST_ASSERT_EQUAL_UINT8(0, e.pos);
}

static void test_advance_refuses_a_known_wall()
{
    Explorer e;
    explorerInit(e);
    explorerObserve(e, true, false, false);
    const uint8_t before = e.pos;
    TEST_ASSERT_FALSE(explorerAdvance(e));
    TEST_ASSERT_EQUAL_UINT8(before, e.pos);
}

static void test_plan_keeps_out_of_the_start_tile_when_another_way_exists()
{
    // S is the start, E1 east of it, NE north of E1, N north of S, with a wall between S and N.
    // Unvisited: W (two steps, through S) and NW (three steps, by NE and N). The nearer is through
    // the start; the planner takes the other.
    Explorer e;
    explorerInit(e);
    uint8_t east1 = 0;
    uint8_t northEast = 0;
    uint8_t north = 0;
    TEST_ASSERT_TRUE(Explorer::neighbour(kStartCell, Dir::East, east1));
    TEST_ASSERT_TRUE(Explorer::neighbour(east1, Dir::North, northEast));
    TEST_ASSERT_TRUE(Explorer::neighbour(kStartCell, Dir::North, north));
    for (const uint8_t idx : {kStartCell, east1, northEast, north}) {
        markVisited(e, idx);
    }
    markWall(e, kStartCell, Dir::South);
    markWall(e, kStartCell, Dir::North);
    markWall(e, east1, Dir::East);
    markWall(e, east1, Dir::South);
    markWall(e, northEast, Dir::North);
    markWall(e, northEast, Dir::East);
    markWall(e, north, Dir::North);
    e.pos = east1;
    e.heading = Dir::West;
    Dir step = Dir::West;
    TEST_ASSERT_TRUE(explorerPlan(e, step));
    TEST_ASSERT_EQUAL(static_cast<int>(Dir::North), static_cast<int>(step));
}

static void test_plan_crosses_the_start_tile_when_it_is_the_only_way()
{
    Explorer e;
    explorerInit(e);
    // A corridor with walls east and west of the start; north is a dead end.
    explorerObserve(e, false, true, true);
    explorerAdvance(e);
    explorerObserve(e, true, true, true);
    Dir step = Dir::North;
    TEST_ASSERT_TRUE(explorerPlan(e, step));
    TEST_ASSERT_EQUAL(static_cast<int>(Dir::South), static_cast<int>(step)); // through the start
}

// ---- Section A -------------------------------------------------------------------------------
static void test_truth_maze_is_one_connected_region()
{
    // Every tile must reach the finish, or a start in the cut-off part could never succeed.
    bool reached[kN][kN] = {};
    int stackR[kN * kN];
    int stackC[kN * kN];
    int top = 0;
    stackR[top] = kFinishRow;
    stackC[top++] = kFinishCol;
    reached[kFinishRow][kFinishCol] = true;
    int count = 1;
    while (top > 0) {
        --top;
        const int r = stackR[top];
        const int c = stackC[top];
        for (uint8_t d = 0; d < 4; ++d) {
            const Dir dir = static_cast<Dir>(d);
            if (truthWall(r, c, dir)) {
                continue;
            }
            const int nr = r + (dir == Dir::South) - (dir == Dir::North);
            const int nc = c + (dir == Dir::East) - (dir == Dir::West);
            if (!reached[nr][nc]) {
                reached[nr][nc] = true;
                ++count;
                stackR[top] = nr;
                stackC[top++] = nc;
            }
        }
    }
    TEST_ASSERT_EQUAL(kN * kN, count);
}

static void test_every_start_tile_and_heading_reaches_the_white_tile()
{
    uint16_t worstMoves = 0;
    for (int r = 0; r < kN; ++r) {
        for (int c = 0; c < kN; ++c) {
            for (uint8_t h = 0; h < 4; ++h) {
                const SimResult res = run(r, c, static_cast<Dir>(h), 0, 1);
                TEST_ASSERT_TRUE_MESSAGE(res.reachedFinish, "did not reach the finish");
                TEST_ASSERT_FALSE_MESSAGE(res.hitWall, "drove into a wall");
                TEST_ASSERT_FALSE_MESSAGE(res.mapWrong, "a checked edge disagrees with the maze");
                if (res.moves > worstMoves) {
                    worstMoves = res.moves;
                }
            }
        }
    }
    // 31 is the worst measured; 40 leaves room for a planner tweak, not for a loop.
    TEST_ASSERT_LESS_OR_EQUAL_UINT16(40, worstMoves);
}

static void test_missed_side_readings_cost_time_not_the_finish()
{
    for (int r = 0; r < kN; ++r) {
        for (int c = 0; c < kN; ++c) {
            for (uint8_t h = 0; h < 4; ++h) {
                for (uint32_t seed = 1; seed <= 5; ++seed) {
                    seeds::note(seed);
                    const SimResult res = run(r, c, static_cast<Dir>(h), 40, seed);
                    TEST_ASSERT_TRUE_MESSAGE(res.reachedFinish, "did not reach the finish");
                    TEST_ASSERT_FALSE_MESSAGE(res.hitWall, "drove into a wall");
                    TEST_ASSERT_FALSE_MESSAGE(res.mapWrong,
                                              "a checked edge disagrees with the maze");
                }
            }
        }
    }
}

static void test_the_start_tile_is_re_entered_only_where_it_cannot_be_avoided()
{
    // The start tile is a chokepoint for some starts and is crossed there: 10 of the 60 runs,
    // down from 30 without the avoidance.
    int reentered = 0;
    for (int r = 0; r < kN; ++r) {
        for (int c = 0; c < kN; ++c) {
            for (uint8_t h = 0; h < 4; ++h) {
                if (r == kFinishRow && c == kFinishCol) {
                    continue;
                }
                const SimResult res = run(r, c, static_cast<Dir>(h), 0, 1);
                reentered += res.startReentries > 0 ? 1 : 0;
            }
        }
    }
    TEST_ASSERT_LESS_OR_EQUAL_INT(10, reentered);
}

// A plan or a route kept out of the start tile never crosses it: what lies only behind it has no
// way, while with a way round the tile is still avoided. Not kept out, it crosses when it must.
static void test_a_plan_and_a_route_kept_out_of_the_start_tile_do_not_cross_it()
{
    using E = maze::Explorer;
    const E::Index s = E::kStart;
    const E::Index north = static_cast<E::Index>(s - E::kSide);
    const E::Index south = static_cast<E::Index>(s + E::kSide);
    for (const bool ring : {false, true}) {
        E e;
        explorerInit(e);
        // A corridor north - start - south, walled on every other side; the robot is in the north
        // tile and has been in the start tile, not in the south one. With `ring`, the east column
        // is a way round the start tile: the east edges of the north and south tiles are open.
        for (const E::Index t : {north, s, south}) {
            markWall(e, t, Dir::West);
        }
        markWall(e, s, Dir::East);
        if (!ring) {
            markWall(e, north, Dir::East);
            markWall(e, south, Dir::East);
        }
        markWall(e, north, Dir::North);
        markWall(e, south, Dir::South);
        markOpen(e, s, Dir::North);
        markOpen(e, s, Dir::South);
        markVisited(e, s);
        markVisited(e, north);
        e.pos = north;
        if (ring) {
            const E::Index a = static_cast<E::Index>(north + 1);
            const E::Index b = static_cast<E::Index>(s + 1);
            const E::Index c = static_cast<E::Index>(south + 1);
            markOpen(e, north, Dir::East);
            markOpen(e, a, Dir::South);
            markOpen(e, b, Dir::South);
            markOpen(e, c, Dir::West);
            for (const E::Index t : {a, b, c}) {
                markWall(e, t, Dir::East);
                markVisited(e, t);
            }
            markWall(e, a, Dir::North);
            markWall(e, c, Dir::South);
        }
        Dir step = Dir::North;
        Dir route = Dir::North;
        if (ring) {
            TEST_ASSERT_TRUE(explorerPlan(e, step, true));
            TEST_ASSERT_EQUAL(static_cast<int>(Dir::East),
                              static_cast<int>(step)); // round, not through
            TEST_ASSERT_TRUE(explorerRoute(e, north, south, route, true));
            TEST_ASSERT_EQUAL(static_cast<int>(Dir::East), static_cast<int>(route));
        } else {
            TEST_ASSERT_FALSE(explorerPlan(e, step, true));
            TEST_ASSERT_FALSE(explorerRoute(e, north, south, route, true));
            // Not kept out of it, the same map has its way through.
            TEST_ASSERT_TRUE(explorerPlan(e, step));
            TEST_ASSERT_EQUAL(static_cast<int>(Dir::South), static_cast<int>(step));
            TEST_ASSERT_TRUE(explorerRoute(e, north, south, route));
            TEST_ASSERT_EQUAL(static_cast<int>(Dir::South), static_cast<int>(route));
        }
    }
}

static void test_starting_on_the_finish_does_not_move()
{
    const SimResult res = run(kFinishRow, kFinishCol, Dir::South, 0, 1);
    TEST_ASSERT_TRUE(res.reachedFinish);
    TEST_ASSERT_EQUAL_UINT16(0, res.moves);
}

static void test_the_cell_ahead_is_visited_once_the_robot_has_been_in_it()
{
    maze::Explorer e;
    maze::explorerInit(e);
    TEST_ASSERT_FALSE(maze::explorerAheadVisited(e));
    maze::explorerObserve(e, false, true, true); // the start cell, a corridor to the north
    TEST_ASSERT_TRUE(maze::explorerAdvance(e));
    maze::explorerObserve(e, false, true, true);
    TEST_ASSERT_FALSE(maze::explorerAheadVisited(e)); // the cell to the north is not
    maze::explorerFace(e, maze::Dir::South);
    TEST_ASSERT_TRUE(maze::explorerAheadVisited(e)); // the start cell behind it is
}

static void test_the_section_b_map_plans_a_path_longer_than_62_tiles()
{
    // A 17 x 17 map (more than 255 cells, so its index is 16 bits) with four wall lines across it,
    // gaps at alternating ends: the way from the south-east corner to the north-west one is a
    // serpentine of 96 tiles. Every cell but the north-west corner is visited.
    using B = ExplorerT<SECTION_B_SIZE_TILES>;
    B e;
    explorerInit(e);
    for (uint16_t i = 1; i < B::kCells; ++i) {
        markVisited(e, static_cast<B::Index>(i));
    }
    const uint8_t gapCol[4] = {0, 16, 0, 16};
    const uint8_t lineRow[4] = {14, 10, 6, 2}; // the wall is south of this row
    for (uint8_t k = 0; k < 4; ++k) {
        for (uint8_t col = 0; col < B::kSide; ++col) {
            if (col != gapCol[k]) {
                markWall(e, static_cast<B::Index>(lineRow[k] * B::kSide + col), Dir::South);
            }
        }
    }
    e.pos = static_cast<B::Index>(B::kCells - 1);
    e.heading = Dir::East;
    uint16_t moves = 0;
    while (e.pos != 0 && moves < 300) {
        Dir step = Dir::North;
        TEST_ASSERT_TRUE(explorerPlan(e, step));
        explorerFace(e, step);
        TEST_ASSERT_TRUE(explorerAdvance(e));
        ++moves;
    }
    TEST_ASSERT_EQUAL_UINT16(96, moves);
}

// Models only the tests use: a unit model (every tile costs 1, turns nothing: the tile count) and
// one where a tile costs 128 and a turn 1 (the fewest tiles, then the fewest turns).
static CostModel tileCountCost()
{
    CostModel m{};
    for (uint8_t k = 1; k <= kMaxRun; ++k) {
        m.straight[k] = k;
    }
    return m;
}

static CostModel tilesThenTurnsCost()
{
    CostModel m{};
    for (uint8_t k = 1; k <= kMaxRun; ++k) {
        m.straight[k] = static_cast<uint16_t>(128 * k);
    }
    m.turn[1] = 1;
    m.turn[2] = 2;
    return m;
}

// ---- The proof ---------------------------------------------------------------------------
// S to G. Known open: S-c, c-d, d-e, e-f and f-G, so 5 steps are known; every other edge is
// unchecked, so 3 (S-a-b-G) are possible. a-b turns out to be a wall.
//   S a b G
//   c d e f
static void test_the_proof_names_the_first_unchecked_edge_until_nothing_can_be_shorter()
{
    Explorer e;
    explorerInit(e);
    const uint8_t s = kStartCell;
    uint8_t a = 0;
    uint8_t c = 0;
    uint8_t d = 0;
    uint8_t x = 0;
    uint8_t f = 0;
    uint8_t g = 0;
    TEST_ASSERT_TRUE(Explorer::neighbour(s, Dir::East, a));
    TEST_ASSERT_TRUE(Explorer::neighbour(s, Dir::South, c));
    TEST_ASSERT_TRUE(Explorer::neighbour(c, Dir::East, d));
    TEST_ASSERT_TRUE(Explorer::neighbour(d, Dir::East, x));
    TEST_ASSERT_TRUE(Explorer::neighbour(x, Dir::East, f));
    TEST_ASSERT_TRUE(Explorer::neighbour(f, Dir::North, g));
    markOpen(e, s, Dir::South);
    markOpen(e, c, Dir::East);
    markOpen(e, d, Dir::East);
    markOpen(e, x, Dir::East);
    markOpen(e, f, Dir::North);

    Proof p = explorerProof(e, s, g, tileCountCost());
    TEST_ASSERT_EQUAL(static_cast<int>(ProofStatus::NotYet), static_cast<int>(p.status));
    TEST_ASSERT_EQUAL_UINT16(3, p.cost);
    TEST_ASSERT_EQUAL_UINT8(s, p.lookTile);
    TEST_ASSERT_EQUAL(static_cast<int>(Dir::East), static_cast<int>(p.lookDir));

    markOpen(e, s, Dir::East); // S-a looked at: open
    p = explorerProof(e, s, g, tileCountCost());
    TEST_ASSERT_EQUAL(static_cast<int>(ProofStatus::NotYet), static_cast<int>(p.status));
    TEST_ASSERT_EQUAL_UINT8(a, p.lookTile); // the unchecked edge nearest the start
    TEST_ASSERT_EQUAL(static_cast<int>(Dir::East), static_cast<int>(p.lookDir));

    markWall(e, a, Dir::East); // a-b is a wall: nothing left can beat 5
    p = explorerProof(e, s, g, tileCountCost());
    TEST_ASSERT_EQUAL(static_cast<int>(ProofStatus::Proved), static_cast<int>(p.status));
    TEST_ASSERT_EQUAL_UINT16(5, p.cost);

    for (uint8_t k = 0; k < 4; ++k) { // a sealed start: no route even with the rest open
        markWall(e, s, static_cast<Dir>(k));
    }
    TEST_ASSERT_EQUAL(static_cast<int>(ProofStatus::NoRoute),
                      static_cast<int>(explorerProof(e, s, g, tileCountCost()).status));
}

// ---- The cost of a route ------------------------------------------------------------------
// The cheapest route by exhaustive search over every simple path, written without Proof.h: a path
// costs the straight of each maximal run plus a turn between runs, from the heading given.
// `avoid`: a cell no path enters.
template <uint8_t N> struct Exhaustive {
    using E = ExplorerT<N>;
    const E &e;
    const CostModel &model;
    bool closed;
    int row0, col0, rows, cols; // the window, in map cells
    int goal;
    int avoid = -1;
    uint32_t best = 0xFFFFFFFFu;
    bool onPath[E::kCells] = {};

    void go(int cell, int heading, int run, uint32_t cost)
    {
        if (cell == goal) {
            const uint32_t total = cost + (run > 0 ? model.straight[run] : 0);
            best = total < best ? total : best;
            return;
        }
        onPath[cell] = true;
        for (int d = 0; d < 4; ++d) {
            const Dir dir = static_cast<Dir>(d);
            typename E::Index next = 0;
            if ((e.cell[cell] & wallBit(dir)) != 0 ||
                (closed && (e.cell[cell] & checkedBit(dir)) == 0) ||
                !E::neighbour(static_cast<typename E::Index>(cell), dir, next)) {
                continue;
            }
            const int r = next / E::kSide;
            const int c = next % E::kSide;
            if (onPath[next] || next == avoid || r < row0 || r >= row0 + rows || c < col0 ||
                c >= col0 + cols) {
                continue;
            }
            if (d == heading) {
                go(next, d, run + 1, cost);
            } else {
                const int quarter = (d - heading) & 3;
                go(next, d, 1,
                   cost + (run > 0 ? model.straight[run] : 0) + model.turn[quarter == 2 ? 2 : 1]);
            }
        }
        onPath[cell] = false;
    }
};

template <uint8_t N>
static uint32_t cheapest(const ExplorerT<N> &e, bool closed, int row0, int col0, int rows, int cols,
                         int from, int goal, const CostModel &model, int heading = 0,
                         int avoid = -1)
{
    Exhaustive<N> x{e, model, closed, row0, col0, rows, cols, goal, avoid};
    x.go(from, heading, 0, 0);
    return x.best;
}

// Edge `d` of maze tile `tile` as the maze has it, recorded on the map whose start cell is the
// maze tile `start`.
template <uint8_t N>
static void markTruth(ExplorerT<N> &e, const RandomMaze &m, int start, int tile, Dir d)
{
    using E = ExplorerT<N>;
    const int cell = E::kStart + (tile / N - start / N) * E::kSide + (tile % N - start % N);
    if ((m.wall[tile] & wallBit(d)) != 0) {
        markWall(e, static_cast<typename E::Index>(cell), d);
    } else {
        markOpen(e, static_cast<typename E::Index>(cell), d);
    }
}

static CostModel testTime()
{
    return timeCost(260.0f, 300.0f, 500.0f, 1500, 2700);
}

// One maze, fully known (every edge checked, every tile visited), 4x4 in the 7x7 map. The fewest
// tiles to the goal (row 1, column 3) is 6 and a zigzag; the fastest takes 8 tiles with fewer
// turns.
static void test_the_proof_costs_the_route_by_the_model()
{
    RandomMaze m = {4, {13, 3, 13, 3, 11, 8, 3, 10, 8, 2, 8, 2, 14, 12, 4, 6}};
    Explorer e;
    explorerInit(e);
    for (int t = 0; t < 16; ++t) {
        markVisited(e, static_cast<uint8_t>(kStartCell + (t / 4) * kSide + t % 4));
        for (uint8_t d = 0; d < 4; ++d) {
            markTruth(e, m, 0, t, static_cast<Dir>(d));
        }
    }
    const uint8_t goal = static_cast<uint8_t>(kStartCell + kSide + 3);
    struct Row {
        CostModel model;
        uint16_t cost;
        uint16_t steps;
    };
    const Row rows[] = {
        {tileCountCost(), 6, 6},
        {tilesThenTurnsCost(), 6 * 128 + 6, 6},
        {testTime(), 1533, 8},
    };
    TEST_ASSERT_TRUE(valid(tileCountCost()) && valid(tilesThenTurnsCost()) && valid(testTime()));
    for (const Row &r : rows) {
        const Proof p = explorerProof(e, kStartCell, goal, r.model);
        TEST_ASSERT_EQUAL(static_cast<int>(ProofStatus::Proved), static_cast<int>(p.status));
        TEST_ASSERT_EQUAL_UINT16(r.cost, p.cost);
        TEST_ASSERT_EQUAL_UINT16(r.steps, p.steps);
    }
}

// Maps with some edges looked at (truthfully), some tiles visited, now and then a visited tile that
// fits no maze: the proof against the search above, in every model. The maze that is there may lie
// anywhere in the map that holds the tiles visited.
static void test_the_proof_matches_an_exhaustive_search_on_partial_maps()
{
    constexpr uint8_t N = SECTION_A_SIZE_TILES;
    const CostModel models[] = {tileCountCost(), tilesThenTurnsCost(), testTime()};
    uint32_t provedByTime = 0;
    for (uint32_t seed = 1; seed <= 150; ++seed) {
        seeds::note(seed);
        const RandomMaze m = randomMaze(N, seed, N);
        uint32_t rng = seed * 31u + 5u;
        const int start = static_cast<int>(nextRandom(rng) % (N * N));
        int goal = static_cast<int>(nextRandom(rng) % (N * N));
        goal = goal == start ? (goal + 1) % (N * N) : goal;
        Explorer e;
        explorerInit(e);
        const int goalCell = kStartCell + (goal / N - start / N) * kSide + (goal % N - start % N);
        bool visited[Explorer::kCells] = {};
        visited[kStartCell] = visited[goalCell] = true;
        for (int t = 0; t < N * N; ++t) {
            for (uint8_t d = 0; d < 4; ++d) {
                if (nextRandom(rng) % 3 != 0) {
                    markTruth(e, m, start, t, static_cast<Dir>(d));
                }
            }
            if (nextRandom(rng) % 4 == 0) {
                const int cell = kStartCell + (t / N - start / N) * kSide + (t % N - start % N);
                markVisited(e, static_cast<uint8_t>(cell));
                visited[cell] = true;
            }
        }
        if (seed % 10 == 0) { // a tile far from the rest
            const int cell = static_cast<int>(nextRandom(rng) % Explorer::kCells);
            markVisited(e, static_cast<uint8_t>(cell));
            visited[cell] = true;
        }
        for (const CostModel &model : models) {
            // The placements, by brute force; the cheapest open route over them; the closed one.
            uint32_t best = 0xFFFFFFFFu;
            bool placed = false;
            for (int c0 = 0; c0 < N; ++c0) {
                for (int r0 = 0; r0 < N; ++r0) {
                    bool holds = true;
                    for (int t = 0; t < Explorer::kCells; ++t) {
                        const int tc = t % kSide;
                        const int tr = t / kSide;
                        holds = holds && (!visited[t] ||
                                          (tc >= c0 && tc < c0 + N && tr >= r0 && tr < r0 + N));
                    }
                    if (holds) {
                        placed = true;
                        const uint32_t cost =
                            cheapest<N>(e, false, r0, c0, N, N, kStartCell, goalCell, model);
                        best = cost < best ? cost : best;
                    }
                }
            }
            const uint32_t known =
                cheapest<N>(e, true, 0, 0, kSide, kSide, kStartCell, goalCell, model);
            ProofStatus want = ProofStatus::NotYet;
            if (!placed || known < best) {
                want = ProofStatus::NoPlacement;
            } else if (best == 0xFFFFFFFFu) {
                want = ProofStatus::NoRoute;
            } else if (known == best) {
                want = ProofStatus::Proved;
            }
            const Proof p = explorerProof(e, kStartCell, static_cast<uint8_t>(goalCell), model);
            TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(want), static_cast<int>(p.status),
                                      "status differs from the exhaustive search");
            if (want == ProofStatus::Proved || want == ProofStatus::NotYet) {
                TEST_ASSERT_EQUAL_UINT32_MESSAGE(best, p.cost, "cost differs");
            }
            if (want == ProofStatus::NotYet) {
                TEST_ASSERT_BITS_LOW(checkedBit(p.lookDir) | wallBit(p.lookDir),
                                     e.cell[p.lookTile]);
            }
            if (want == ProofStatus::Proved && model.turn[1] == 0) {
                TEST_ASSERT_EQUAL_UINT16(p.cost, p.steps);
            }
            provedByTime +=
                (want == ProofStatus::Proved && model.turn[1] > 100 && p.steps > 0) ? 1 : 0;
        }
    }
    TEST_ASSERT_GREATER_THAN_UINT32_MESSAGE(0, provedByTime,
                                            "no case was proved under the time model");
}

// Follows the planned route to `goal` from where the map's robot stands, and returns what it costs.
// `crossed`: it enters the start tile.
static uint32_t followRoute(Explorer e, const TimedRoute &route, int goal, const CostModel &model,
                            bool &crossed)
{
    uint32_t cost = 0;
    int run = 0;
    crossed = false;
    Dir looked = Dir::North; // the step from a tile, read one tile before the robot is on it
    for (int steps = 0; e.pos != goal && steps < Explorer::kCells; ++steps) {
        Dir d = Dir::North;
        TEST_ASSERT_TRUE_MESSAGE(explorerRouteNext(e, route, d), "the route stops short");
        if (steps > 0) {
            TEST_ASSERT_EQUAL(static_cast<int>(looked), static_cast<int>(d));
        }
        Explorer::Index ahead = 0;
        TEST_ASSERT_TRUE(Explorer::neighbour(e.pos, d, ahead));
        TEST_ASSERT_EQUAL(ahead != goal, explorerRouteStepFrom(e, route, ahead, looked));
        if (d != e.heading) {
            const int quarter = (static_cast<int>(d) - static_cast<int>(e.heading)) & 3;
            cost += (run > 0 ? model.straight[run] : 0) + model.turn[quarter == 2 ? 2 : 1];
            run = 0;
            e.heading = d;
        }
        ++run;
        TEST_ASSERT_TRUE(explorerAdvance(e));
        crossed = crossed || e.pos == kStartCell;
    }
    TEST_ASSERT_EQUAL(goal, e.pos);
    return cost + (run > 0 ? model.straight[run] : 0);
}

// The route a kept run drives, from any tile and heading, on partly looked-at mazes: the cheapest
// over checked edges that keeps out of the start tile, or through it where there is no other and
// that is allowed. A wall recorded on the way ahead ends it.
static void test_the_planned_route_is_the_cheapest_over_checked_edges()
{
    constexpr uint8_t N = SECTION_A_SIZE_TILES;
    const CostModel model = testTime();
    int planned = 0;
    int throughStart = 0;
    for (uint32_t seed = 1; seed <= 300; ++seed) {
        seeds::note(seed);
        const RandomMaze m = randomMaze(N, seed, N);
        uint32_t rng = seed * 17u + 3u;
        const int start = static_cast<int>(nextRandom(rng) % (N * N));
        const int from = static_cast<int>(nextRandom(rng) % (N * N));
        int goal = static_cast<int>(nextRandom(rng) % (N * N));
        goal = goal == from ? (goal + 1) % (N * N) : goal;
        auto cellOf = [&](int t) {
            return static_cast<uint8_t>(kStartCell + (t / N - start / N) * kSide +
                                        (t % N - start % N));
        };
        Explorer e;
        explorerInit(e);
        for (int t = 0; t < N * N; ++t) {
            for (uint8_t d = 0; d < 4; ++d) {
                if (nextRandom(rng) % 5 != 0) {
                    markTruth(e, m, start, t, static_cast<Dir>(d));
                }
            }
        }
        e.pos = cellOf(from);
        e.heading = static_cast<Dir>(nextRandom(rng) & 3);
        const int h = static_cast<int>(e.heading);
        const uint32_t clear =
            cheapest<N>(e, true, 0, 0, kSide, kSide, e.pos, cellOf(goal), model, h, kStartCell);
        const uint32_t any =
            cheapest<N>(e, true, 0, 0, kSide, kSide, e.pos, cellOf(goal), model, h);
        for (const bool mustAvoidStart : {false, true}) {
            const uint32_t want = clear != 0xFFFFFFFFu || mustAvoidStart ? clear : any;
            Explorer map = e;
            TimedRoute route;
            const bool found = explorerPlanRoute(map, cellOf(goal), model, mustAvoidStart, route);
            TEST_ASSERT_EQUAL(want != 0xFFFFFFFFu, found);
            if (!found) {
                continue;
            }
            ++planned;
            bool crossed = false;
            TEST_ASSERT_EQUAL_UINT32(want, followRoute(map, route, cellOf(goal), model, crossed));
            throughStart += crossed ? 1 : 0;
            TEST_ASSERT_TRUE(!crossed || clear == 0xFFFFFFFFu);
            // A wall found on the first edge of the way: the route is no longer one.
            Dir first = Dir::North;
            TEST_ASSERT_TRUE(explorerRouteNext(map, route, first));
            markWall(map, map.pos, first);
            TEST_ASSERT_FALSE(explorerRouteNext(map, route, first));
        }
    }
    TEST_ASSERT_GREATER_THAN_INT(100, planned);
    TEST_ASSERT_GREATER_THAN_INT(0, throughStart);

    // A stray "open" through an outer wall reaches wider than any maze: the way is still planned,
    // inside a placement that holds it, wherever that falls in the order they are searched.
    for (const Dir around : {Dir::North, Dir::South}) {
        Explorer e;
        explorerInit(e);
        for (uint8_t c = kStartCell; c > kStartCell - 3; --c) {
            markOpen(e, c, Dir::West);
        }
        markOpen(e, static_cast<uint8_t>(kStartCell + 2), Dir::East);
        const uint8_t side =
            static_cast<uint8_t>(around == Dir::North ? kStartCell - kSide : kStartCell + kSide);
        markOpen(e, kStartCell, around);
        markOpen(e, side, Dir::East);
        markOpen(e, static_cast<uint8_t>(side + 1), opposite(around));
        const uint8_t goal = static_cast<uint8_t>(kStartCell + 1);
        TimedRoute route;
        TEST_ASSERT_TRUE(explorerPlanRoute(e, goal, model, false, route));
        bool crossed = false;
        followRoute(e, route, goal, model, crossed);
    }
}

// Random mazes with loops, on the maps of Section A (4x4 in 7x7) and Section B (9x9 in 17x17): from
// a start tile and a goal, look at whatever edge the proof names until it says "proved", in every
// model. The cost must be the true cheapest, which a search over the maze itself finds.
template <uint8_t N> static void proveRandomMazes(uint32_t firstSeed, uint32_t lastSeed)
{
    using E = ExplorerT<N>;
    const CostModel models[] = {tileCountCost(), tilesThenTurnsCost(), testTime()};
    for (uint32_t seed = firstSeed; seed <= lastSeed; ++seed) {
        seeds::note(seed);
        const RandomMaze m = randomMaze(N, seed, N);
        uint32_t rng = seed + 7u;
        const int start = static_cast<int>(nextRandom(rng) % (N * N));
        int goal = static_cast<int>(nextRandom(rng) % (N * N));
        goal = goal == start ? (goal + 1) % (N * N) : goal;
        // Map cell of maze tile (r, c): as many rows and columns from the start cell.
        const int row0 = start / N;
        const int col0 = start % N;
        const typename E::Index goalCell = static_cast<typename E::Index>(
            E::kStart + (goal / N - row0) * E::kSide + (goal % N - col0));
        E truth; // the whole maze, every edge looked at
        explorerInit(truth);
        for (int t = 0; t < N * N; ++t) {
            for (uint8_t d = 0; d < 4; ++d) {
                markTruth(truth, m, start, t, static_cast<Dir>(d));
            }
        }
        for (const CostModel &model : models) {
            const uint32_t best = cheapest<N>(truth, true, E::kSide / 2 - row0, E::kSide / 2 - col0,
                                              N, N, E::kStart, goalCell, model);
            E e;
            explorerInit(e);
            bool proved = false;
            for (uint16_t looks = 0; looks < 4 * E::kCells && !proved; ++looks) {
                const Placements pl = explorerPlacements(e, goalCell);
                TEST_ASSERT_TRUE_MESSAGE(((pl.cols >> (N - 1 - col0)) & 1) != 0 &&
                                             ((pl.rows >> (N - 1 - row0)) & 1) != 0,
                                         "the maze that is there was ruled out");
                const Proof p = explorerProof(e, E::kStart, goalCell, model);
                TEST_ASSERT_NOT_EQUAL(static_cast<int>(ProofStatus::NoRoute),
                                      static_cast<int>(p.status));
                TEST_ASSERT_LESS_OR_EQUAL_UINT32_MESSAGE(best, p.cost, "a bound above the truth");
                if (p.status == ProofStatus::Proved) {
                    TEST_ASSERT_EQUAL_UINT32_MESSAGE(best, p.cost,
                                                     "proved a route that is not best");
                    proved = true;
                    continue;
                }
                TEST_ASSERT_BITS_LOW(checkedBit(p.lookDir), e.cell[p.lookTile]); // a new edge
                markVisited(e, static_cast<typename E::Index>(p.lookTile)); // the robot goes there
                const int r = row0 + p.lookTile / E::kSide - E::kSide / 2;
                const int c = col0 + p.lookTile % E::kSide - E::kSide / 2;
                markTruth(e, m, start, r * N + c, p.lookDir);
            }
            TEST_ASSERT_TRUE_MESSAGE(proved, "the proof did not end");
        }
    }
}

static void test_the_proof_finds_the_true_cheapest_route_on_random_mazes()
{
    proveRandomMazes<SECTION_A_SIZE_TILES>(1, 20);
    proveRandomMazes<SECTION_B_SIZE_TILES>(1, 3);
}

// ---- Where the maze lies ---------------------------------------------------------------
// Placements against a brute force over every offset from -N to 2N: a window holds the maze if it
// contains every tile the robot has been on. Evidence is made inside a random true window, and a
// tenth of the cases add a visited tile anywhere (a contradiction, often). Open edges are marked
// at random and must change nothing.
template <uint8_t N> static void placementsMatchBruteForce(uint32_t cases)
{
    using E = ExplorerT<N>;
    using Index = typename E::Index;
    uint32_t rng = 99u + N;
    for (uint32_t i = 0; i < cases; ++i) {
        const int col0 = static_cast<int>(nextRandom(rng) % N);
        const int row0 = static_cast<int>(nextRandom(rng) % N);
        E e;
        explorerInit(e);
        auto inside = [&]() {
            return static_cast<Index>((row0 + nextRandom(rng) % N) * E::kSide + col0 +
                                      nextRandom(rng) % N);
        };
        for (int k = static_cast<int>(nextRandom(rng) % 12); k > 0; --k) {
            markVisited(e, inside());
        }
        e.pos = inside();
        const Index goal = inside();
        if (i % 10 == 0) {
            markVisited(e, static_cast<Index>(nextRandom(rng) % E::kCells));
        }
        for (int k = static_cast<int>(nextRandom(rng) % 20); k > 0; --k) {
            markOpen(e, static_cast<Index>(nextRandom(rng) % E::kCells),
                     static_cast<Dir>(nextRandom(rng) & 3));
        }
        const Placements pl = explorerPlacements(e, goal);
        for (int c = -N; c <= 2 * N; ++c) {
            for (int r = -N; r <= 2 * N; ++r) {
                bool holds = true;
                for (uint16_t t = 0; t < E::kCells; ++t) {
                    const bool been = t == E::kStart || t == e.pos || t == goal ||
                                      explorerVisited(e, static_cast<Index>(t));
                    const int tc = t % E::kSide;
                    const int tr = t / E::kSide;
                    holds = holds && (!been || (tc >= c && tc < c + N && tr >= r && tr < r + N));
                }
                const bool offered = c >= 0 && c < N && r >= 0 && r < N &&
                                     ((pl.cols >> c) & 1) != 0 && ((pl.rows >> r) & 1) != 0;
                TEST_ASSERT_EQUAL_MESSAGE(holds, offered, "placement differs from the brute force");
            }
        }
        if (i % 10 != 0) {
            TEST_ASSERT_TRUE_MESSAGE(((pl.cols >> col0) & 1) != 0 && ((pl.rows >> row0) & 1) != 0,
                                     "the maze that is there was ruled out");
        }
    }
}

static void test_placements_are_the_offsets_that_hold_every_tile_the_robot_has_been_on()
{
    placementsMatchBruteForce<SECTION_A_SIZE_TILES>(300);
    placementsMatchBruteForce<SECTION_B_SIZE_TILES>(100);

    Explorer e; // 4x4 in 7x7: the start is row 3, column 3
    explorerInit(e);
    const uint8_t start = kStartCell;
    Placements pl = explorerPlacements(e, start);
    TEST_ASSERT_EQUAL_UINT16(0xF, pl.cols);
    TEST_ASSERT_EQUAL_UINT16(0xF, pl.rows);
    // The goal is stopped on, never visited, and still inside: three columns east of the start.
    pl = explorerPlacements(e, static_cast<uint8_t>(start + 3));
    TEST_ASSERT_EQUAL_UINT16(0x8, pl.cols);
    TEST_ASSERT_EQUAL_UINT16(0xF, pl.rows);
    // Four columns visited: the maze is exactly there.
    markVisited(e, static_cast<uint8_t>(start - 3));
    pl = explorerPlacements(e, start);
    TEST_ASSERT_EQUAL_UINT16(0x1, pl.cols);
    // An edge heard open beyond it moves nothing.
    markOpen(e, start, Dir::East);
    markOpen(e, static_cast<uint8_t>(start + 3), Dir::East);
    TEST_ASSERT_EQUAL_UINT16(0x1, explorerPlacements(e, start).cols);
    // Seven columns visited do not fit in a 4-wide maze.
    markVisited(e, static_cast<uint8_t>(start + 3));
    TEST_ASSERT_FALSE(explorerPlacements(e, start).any());
    TEST_ASSERT_EQUAL(static_cast<int>(ProofStatus::NoPlacement),
                      static_cast<int>(explorerProof(e, start, start, tileCountCost()).status));
}

// The start is walled in on three sides and the way on is east, but the visited tiles say the maze
// ends in the start's column: a path through the column beyond is not a path.
static void test_the_proof_never_goes_through_a_tile_outside_the_maze()
{
    Explorer e;
    explorerInit(e);
    const uint8_t start = kStartCell;
    for (const Dir d : {Dir::North, Dir::West, Dir::South}) {
        markWall(e, start, d);
    }
    markVisited(e, static_cast<uint8_t>(start - 3)); // column 0: the maze spans columns 0 to 3
    const uint8_t goal = static_cast<uint8_t>(start - 2 * kSide);
    TEST_ASSERT_EQUAL(static_cast<int>(ProofStatus::NoRoute),
                      static_cast<int>(explorerProof(e, start, goal, tileCountCost()).status));
    // Stray "open" readings make a checked path round through column 4: no maze holds the map.
    markOpen(e, start, Dir::East);
    markOpen(e, static_cast<uint8_t>(start + 1), Dir::North);
    markOpen(e, static_cast<uint8_t>(start + 1 - kSide), Dir::North);
    markOpen(e, static_cast<uint8_t>(start + 1 - 2 * kSide), Dir::West);
    TEST_ASSERT_EQUAL(static_cast<int>(ProofStatus::NoPlacement),
                      static_cast<int>(explorerProof(e, start, goal, tileCountCost()).status));

    // Checked edges that run six tiles along a row reach beyond any maze. With the goal one tile
    // north, reached by a checked edge, that is no reason to drop the proof: the edges past the
    // maze are ignored, as stray echoes are.
    Explorer wide;
    explorerInit(wide);
    for (uint8_t k = 0; k < 5; ++k) {
        markOpen(wide, static_cast<uint8_t>(start - 2 + k), Dir::East);
    }
    markOpen(wide, start, Dir::North);
    const Proof p =
        explorerProof(wide, start, static_cast<uint8_t>(start - kSide), tileCountCost());
    TEST_ASSERT_EQUAL(static_cast<int>(ProofStatus::Proved), static_cast<int>(p.status));
    TEST_ASSERT_EQUAL_UINT16(1, p.cost);
}

// The best way round inside the maze is longer than the one through the column beyond it, and the
// look is named on the first.
static void test_the_edge_to_look_at_is_on_the_best_path_inside_the_maze()
{
    Explorer e;
    explorerInit(e);
    const uint8_t start = kStartCell;
    markWall(e, start, Dir::North);
    markWall(e, static_cast<uint8_t>(start - 1), Dir::North);
    markVisited(e, static_cast<uint8_t>(start - 3)); // the maze spans columns 0 to 3
    const uint8_t goal = static_cast<uint8_t>(start - kSide);
    const Proof p = explorerProof(e, start, goal, tileCountCost());
    TEST_ASSERT_EQUAL(static_cast<int>(ProofStatus::NotYet), static_cast<int>(p.status));
    TEST_ASSERT_EQUAL_UINT16(5,
                             p.cost); // west, west, north, east, east; through column 4 it is 3
    TEST_ASSERT_EQUAL_UINT8(start, p.lookTile);
    TEST_ASSERT_EQUAL(static_cast<int>(Dir::West), static_cast<int>(p.lookDir));
}

void tearDown(void)
{
    seeds::report();
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_the_spec_is_native_safe);
    RUN_TEST(test_turns);
    RUN_TEST(test_an_edge_looked_at_is_recorded_on_both_sides_of_the_edge);
    RUN_TEST(test_side_walls_follow_the_heading);
    RUN_TEST(test_a_wall_is_never_erased);
    RUN_TEST(test_the_start_tile_is_checked_against_a_kept_map);
    RUN_TEST(test_plan_goes_straight_when_everything_is_open);
    RUN_TEST(test_plan_goes_around_a_known_wall);
    RUN_TEST(test_plan_returns_through_visited_cells_to_the_nearest_unvisited);
    RUN_TEST(test_plan_keeps_out_of_the_start_tile_when_another_way_exists);
    RUN_TEST(test_plan_crosses_the_start_tile_when_it_is_the_only_way);
    RUN_TEST(test_plan_reports_a_sealed_cell);
    RUN_TEST(test_rescan_forgets_the_walls_and_keeps_the_pose);
    RUN_TEST(test_retreat_undoes_an_advance);
    RUN_TEST(test_retreat_stops_at_the_map_edge);
    RUN_TEST(test_advance_refuses_a_known_wall);
    RUN_TEST(test_truth_maze_is_one_connected_region);
    RUN_TEST(test_every_start_tile_and_heading_reaches_the_white_tile);
    RUN_TEST(test_missed_side_readings_cost_time_not_the_finish);
    RUN_TEST(test_the_start_tile_is_re_entered_only_where_it_cannot_be_avoided);
    RUN_TEST(test_a_plan_and_a_route_kept_out_of_the_start_tile_do_not_cross_it);
    RUN_TEST(test_starting_on_the_finish_does_not_move);
    RUN_TEST(test_the_cell_ahead_is_visited_once_the_robot_has_been_in_it);
    RUN_TEST(test_the_section_b_map_plans_a_path_longer_than_62_tiles);
    RUN_TEST(test_the_proof_names_the_first_unchecked_edge_until_nothing_can_be_shorter);
    RUN_TEST(test_the_proof_costs_the_route_by_the_model);
    RUN_TEST(test_the_proof_matches_an_exhaustive_search_on_partial_maps);
    RUN_TEST(test_the_planned_route_is_the_cheapest_over_checked_edges);
    RUN_TEST(test_the_proof_finds_the_true_cheapest_route_on_random_mazes);
    RUN_TEST(test_placements_are_the_offsets_that_hold_every_tile_the_robot_has_been_on);
    RUN_TEST(test_the_proof_never_goes_through_a_tile_outside_the_maze);
    RUN_TEST(test_the_edge_to_look_at_is_on_the_best_path_inside_the_maze);
    return UNITY_END();
}
