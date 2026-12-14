// ============================================================================
// mission/KeptRun.h  --  the maps kept from the exploring trial, loaded into the mission for the
// safe and fast runs. Pure logic, no hardware, no Arduino.h.
// docs/architecture/modules/kept_run.md
// ============================================================================

#pragma once

#include "mission/MissionManager.h"
#include "store/MapStore.h"

// Checked edges lead from the start tile to `goal`. Uses the planner's scratch.
template <uint8_t N>
inline bool keptRunDrivable(maze::ExplorerT<N> &map, typename maze::ExplorerT<N>::Index goal)
{
    maze::Dir first;
    return goal == maze::ExplorerT<N>::kStart ||
           maze::explorerRoute(map, maze::ExplorerT<N>::kStart, goal, first);
}

// Adopt the marker and finish once the maps are in the mission. False if they cannot carry a run:
// no marker or way out, no finish, or no checked way to a goal.
inline bool keptRunAdopt(MissionManager &ms, const StoredMarker &marker, const StoredRun &run)
{
    if (!marker.known || !marker.exitKnown || !run.finishKnown || marker.exit > 3 ||
        marker.tile >= StoreMapA::kCells || run.finish >= StoreMapB::kCells) {
        return false;
    }
    if (!keptRunDrivable(ms.explore.map, static_cast<StoreMapA::Index>(marker.tile)) ||
        !keptRunDrivable(ms.exploreB.map, static_cast<StoreMapB::Index>(run.finish))) {
        return false;
    }
    ms.marker.tile = marker.tile;
    ms.marker.tileKnown = true;
    ms.marker.exitKnown = true;
    ms.marker.exitDir = static_cast<maze::Dir>(marker.exit);
    ms.sectionB.finish = static_cast<StoreMapB::Index>(run.finish);
    ms.sectionB.finishKnown = true;
    ms.sectionB.proved = run.proved;
    return true;
}

// Read the EEPROM maps into a fresh mission, in place: a copy would not fit the stack. False if
// missing, damaged or unusable.
inline bool keptRunRead(MissionManager &ms, const EepromPort &port)
{
    StoredMarker marker;
    StoredRun run;
    if (!storeReadMapA(port, ms.explore.map, marker) ||
        !storeReadMapB(port, ms.exploreB.map, run) || !keptRunAdopt(ms, marker, run)) {
        return false;
    }
    storeReadLine(port, ms.lineRec.profile); // the line's bends, if the explore saved them
    return true;
}
