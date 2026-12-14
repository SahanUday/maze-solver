# section_b

Section B: explore from the entry tile until the finish, then prove the path.

- **Code:** [SectionB.h](../../../include/mission/SectionB.h),
  [FinishSource.h](../../../include/mission/FinishSource.h)
- **Tests:** [test_section_b_proof](../../../test/unit/test_section_b_proof/)

It uses the same explorer ([cell_explorer](cell_explorer.md)) and proof ([prove](prove.md)) as Section A, on a
17 x 17 start-relative map, which holds the 9 x 9 maze wherever the entry is.

## Flow

```mermaid
flowchart LR
    en["enter:<br/>new map, edge behind closed"] --> ex["explore"]
    ex -->|"80 mm of white"| stop["stop on the finish tile"]
    stop --> pr["prove the path"]
```

- **The finish** is a long run of white under the IR array, wherever the tile is. Marker frames are too short to
  count. It is only armed once the array has been off white, so the white of the bridge board can't trigger it.
  The detector is a plug-in (`FinishSource`), so another can replace it.
- **The edge behind** the robot (the bridge's opening) is a wall on the map, kept through rescans, or the explorer
  would drive back out.
- Dead ends are left in reverse, which matters here: the finish is often one.

## Interface

| Function | Does |
|---|---|
| `sectionBEnter(sb, ce, fb, closeBehind)` | begin the map on this tile |
| `sectionBExploreStep` | one tick; `Done` when standing on the finish |
| `sectionBProveStep` | one tick of the proof |

## Limits

- Started alone at `BExplore`, the edge behind is not closed and the robot can leave through the opening. Test
  Section B from `BEntry`.
