// ============================================================================
//  mission/KeptRun.h  --  the maps kept from the exploring trial, put into the mission for the
//  safe run and the fast run. Pure logic, no hardware, no Arduino.h - testable under env:native.
//
//  The exploring trial leaves both maps, the marker's tile, the way out of it and Section B's
//  finish in the EEPROM (RunSave.h). A run on them (MissionParams::kept) begins on the start tile
//  with the maps and the marker as the exploring left them, and every part that explored drives
//  to a known tile instead. ADR 0038.
// ============================================================================

#pragma once

#include "mission/MissionManager.h"
#include "store/MapStore.h"

// A run can be driven on `map`: checked edges lead from its start tile to `goal`. Uses the
// planner's scratch.
template <uint8_t N>
inline bool keptRunDrivable(maze::ExplorerT<N> &map, typename maze::ExplorerT<N>::Index goal)
{
    maze::Dir first;
    return goal == maze::ExplorerT<N>::kStart ||
           maze::explorerRoute(map, maze::ExplorerT<N>::kStart, goal, first);
}

// The marker and the finish of the kept run, once its maps are in `ms.explore.map` and
// `ms.exploreB.map` (from the start tile and the entry tile, facing North: storeReadMapA/B). False
// if they cannot carry a run: the marker's tile or the way out of it was not found, Section B has
// no finish, or a map has no checked way to its goal.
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

// The maps in the EEPROM into `ms`, fresh from missionReset(). False if either is missing or
// damaged, or they cannot carry a run. Read straight into the mission: a copy would not fit the
// stack.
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
