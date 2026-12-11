// ============================================================================
//  tools/bench/start_check.cpp  --  `ck` and `cc`: the mission's start-tile check (#65), run by
//  hand.
// ============================================================================

#include "bench.h"
#include "commands.h"
#include "mission/CellExplorer.h"

namespace bench
{

// `ck` keeps the walls read here as the start tile of a map, recorded as exploring records them;
// `cc` reads them again and runs the explorer's own start check against that map (what
// cellExplorerDriveTo(..., checkHere) does before a stored map is driven). Both stand and vote for
// SECTION_A_SENSE_MS, as the check does. The motors stay off.

namespace
{

CellExplorer g_check; // map: the kept start tile, facing North; votes: the reading in progress
bool g_checkKeep = false;
bool g_checkKept = false;

} // namespace

void checkBegin(bool keep)
{
    if (!keep && !g_checkKept) {
        Serial.println(F("# nothing kept yet: ck first"));
        return;
    }
    if (keep) {
        cellExplorerReset(g_check);
        g_checkKept = false;
    } else {
        cell_explorer_detail::clearVotes(g_check); // the kept map stays
    }
    g_checkKeep = keep;
    g_act = Activity::Check;
    Serial.println(keep ? F("# reading the walls to keep - hands off the robot")
                        : F("# reading the walls to compare - hands off the robot"));
}

// One side's votes: present, open, no echo; and what they say.
void checkPrintSide(const __FlashStringHelper *name, const uint8_t (&v)[3])
{
    const maze::EdgeHeard e = cell_explorer_detail::edgeHeard(v);
    Serial.print(F("check,"));
    Serial.print(name);
    printCsv(v[0]);
    printCsv(v[1]);
    printCsv(v[2]);
    Serial.print(',');
    Serial.println(!e.heard ? F("not heard") : (e.wall ? F("WALL") : F("open")));
}

void checkFinish()
{
    g_act = Activity::Idle;
    Serial.println(F("# check,side,present,open,no echo,verdict"));
    checkPrintSide(F("front"), g_check.votes[0]);
    checkPrintSide(F("left"), g_check.votes[1]);
    checkPrintSide(F("right"), g_check.votes[2]);
    if (g_checkKeep) {
        cell_explorer_detail::observeVotes(g_check); // as exploring records the start tile
        g_checkKept = true;
        Serial.println(F("# kept as the start tile. Now move the robot, put it back, then cc"));
        return;
    }
    const maze::Agreement a = cell_explorer_detail::agreementWithMap(g_check);
    switch (a) {
        case maze::Agreement::Agrees:
            Serial.println(F("result,AGREES"));
            break;
        case maze::Agreement::Disagrees:
            Serial.println(F("result,DISAGREES"));
            break;
        case maze::Agreement::NothingCompared:
            Serial.println(F("result,NOTHING COMPARED"));
            break;
    }
    Serial.println(a == maze::Agreement::Agrees ? F("# a speed run would drive from here")
                                                : F("# a speed run would stop here: MapMismatch"));
}

void checkTick()
{
    cell_explorer_detail::voteStanding(g_check.votes[0], g_check.votes[1], g_check.votes[2],
                                       g_per.walls);
    g_check.senseMs = static_cast<uint16_t>(g_check.senseMs + CONTROL_LOOP_PERIOD_MS);
    if (g_check.senseMs >= SECTION_A_SENSE_MS) {
        checkFinish();
    }
}

} // namespace bench
