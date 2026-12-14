# storage

What the EEPROM keeps between power-ups: the IR line calibration, Section A's map, Section B's map
with the run's finish, and the line's shape ([line_profile](line_profile.md)). Pure logic in `include/store/` (`EepromPort.h`, `MapStore.h`)
and `include/mission/RunSave.h`; the robot's EEPROM in `src/app/eeprom_avr.h`; the calibration's own
way in for `main.cpp` and the bench firmware in `src/line_cal_store.*`. Tests in `test/unit/test_store/`,
`test/unit/test_run_save/` and `test/unit/test_run_loop/`,
against a fake EEPROM (`test/support/FakeEeprom.h`). Why it is built this way:
[0030](../decisions/0030-one-eeprom-layout-for-the-calibration-and-the-maps.md).

## The layout

| Address | Bytes | Block | Payload |
|---|---|---|---|
| 0 | 68 | old calibration record | read to move it into the layout, then retired (magic cleared) |
| 128 | 5 | header | magic `0x4D53` ("MS"), layout version (`STORE_LAYOUT_VERSION`, 1) |
| 136 | 66 | calibration | `white[8]`, `black[8]` (2 bytes each), `scale[8]` (4 bytes each) |
| 208 | 64 | map A | 49 cell bytes, 7 visited bytes of the 7x7 map, then the marker: known (1), its tile (1), the way out known (1) and its direction (1), the proved length (2) |
| 272, 608 | 335 each | map B, slots 0 and 1 | sequence number (2), 289 cell bytes, 37 visited bytes of the 17x17 map, then the run: finish known (1), finish tile (2), proved length (2) |
| 944 | 75 | line | sample count (1), then `LINE_PROFILE_MAX` (72) headings, one signed byte each (2 degree steps), every 60 mm of the line |

Every value is low byte first. Each block ends with a CRC-16/CCITT-FALSE (polynomial `0x1021`, from
`0xFFFF`) over the block's format version, its id (header 1, calibration 2, map A 3, map B 4 and 5) and
the payload, low byte first (the line's id is 6). The formats are `STORE_CAL_FORMAT`,
`STORE_MAP_A_FORMAT`, `STORE_MAP_B_FORMAT` and `STORE_LINE_FORMAT` (1, 3, 1 and 1; the header's is the
layout version): a change inside one block bumps its
format and costs only that block. `STORE_LAYOUT_VERSION` is bumped only when a block moves, and then
every block is refused. The addresses and sizes are `constexpr` in `MapStore.h`, with
`static_assert`s that no block overlaps another or the old record, and that the layout fits
`EEPROM_BYTES` (`spec/fixed/Hardware.h`).

## Interface

- `EepromPort` - `read(ctx, addr)`, `write(ctx, addr, value)` (starts a write and returns), `ready(ctx)`,
  an optional `idle(ctx)` called on every wait for the chip, and their context. `eepromAvrPort()` is
  the robot's. `eepromUpdate()` writes a byte only if it differs.
- `storeCheck(port)` - a `StoreStatus`: which blocks are good, and map B's newest good slot (-1 if none)
  and its sequence number. Without a good header of this version, none is.
- `storeReadLine(port, line)`, `storeSaveLine(port, line)` - the line's block, as the maps' (a count
  past `LINE_PROFILE_MAX` reads as damaged).
- `storeReadCalibration(port, cal)`, `storeReadMapA(port, map)`, `storeReadMapB(port, map, run)` - the
  block into the robot's own types if it is good; false, and nothing changed, if not. A map read back
  stands on its start tile facing North, as a new one does.
- `storeLoadCalibration(port, cal, migrated)` - the calibration at boot: the block, else the old record
  moved into the layout and read back (`migrated`).
- `storeSaveHeader()`, `storeSaveMapA()`, `storeSaveMapB(slot, seq, map, run)`, `storeSaveCalibration()` -
  one block (the calibration with its header), waiting for every byte, then read back against the CRC
  that was written; written once more if it did not match; false after a second miss. Each takes an
  optional `uint16_t *written` that gains the bytes that needed a write. The calibration's also retires
  the old record once both blocks read back.
- `RunSave` - `runSaveInit(rs, port, status)`, `runSaveArm(rs, explore)`, `runSaveWriteBack(rs, safe)`,
  `runSaveTick(rs, mission)` after each mission tick (notes that a save is due; it searches the mission's maps,
  so it takes the mission to change), `runSaveDue()`, `runSaveNow(rs, mission)` (writes it; true if every
  block read back), `runSaveFailed()`.
- `RunLoop` ([run_loop](run_loop.md)) holds a `RunSave`: `runLoopSetStore()`, `runLoopSaveDue()`,
  `runLoopSave()`, and `runLoopPanelRun()`, the run as the panel shows it.

## How it works

**At boot** `main.cpp` loads the calibration (`lineCalLoad()`, moving the old record if needed, about
0.25 s once), then `storeCheck()`s the layout and hands the result to the run loop. It prints whether
each map is kept. The safe and the fast run read them ([kept_run](kept_run.md)).

**During a run** `runSaveTick()` watches the mission. When Section A's last part ends with the way out
known (`AProve` done, or `AExplore` when it is the last part), before `AExit` begins, it notes a save of map A with the marker's tile, the way out and the proved length (0 when
unproved). That save first makes both of map B's slots unreadable (`storeInvalidateMapB`: one byte of
each good slot's CRC is inverted and the slot read again) and forgets the newest good slot and
sequence, then writes map A: a map B kept from an earlier run never pairs with a new map A, and a power
cut between the two leaves no map B rather than a mismatched one. When Section B's finish is first told
it notes a save of map B with the finish; when `BProve` ends, of map B with the proved length, unless what
the proof recorded has left no checked way from the entry tile to the finish (the copy saved there stays). Each
event once, only in a run armed by explore mode. Map B goes to the slot that does not hold the newest
good copy, with the next sequence number; that slot becomes the newest good one once its save is read
back. Saving map A took 153-199 ms on the robot (41-54 bytes written, 2026-12-03). The path itself is not stored: it is recomputed from the map
between the start tile and the marker's tile
([0032](../decisions/0032-prove-section-a-and-stop-on-the-marker-tile.md)).

**The line** ([line_profile](line_profile.md)) is saved with map B at the first finish of an explore
run, and when a safe run ends (its corrections' save, even with no map to correct), if the run recorded
one; the safe and the fast run read it with the maps, and a missing one only leaves the fast run without
it. The safe run keeps the record it read where its own is more than `LINE_PROFILE_SLACK` samples longer
(`lineProfileReplaces`): it wandered, or lost the line. Saving it beside map B is not tied to the maps' pairing: a line kept from another course is replaced
by the next explore or safe run.

**The safe run's corrections** ([kept_run](kept_run.md)). When a run set to write back (`runSaveWriteBack`) is
`Done`, each map a reading changed (`edits`) and that still has a checked way from its start tile to its goal
is saved, with the proved length 0. A map not changed is not written. Map B is not made unreadable with a
corrected map A: both are of one course. Map B goes to its other slot as ever; map A has one, so a power cut
while it is written leaves no usable map A.

**A save** is made by `main.cpp` in the tick that made it due, in place of applying that tick's command:
`motorsEnable(false)` (both duties zero, the drivers off), `runLoopSave()`, a return. The next tick goes
on from the robot at rest. For each block the bytes are written in order, the CRC last, each only if it
differs and only when the chip is ready, then the block is read and compared with the CRC just written;
a mismatch writes it again, a second one fails it. A block that fails does not stop the next one, and
the save is `failed`. While it waits, `EepromPort::idle` shows `PanelRun::Saving` on the LEDs.

**The panel** ([panel](panel.md)) shows both LEDs solid during a save; after it, `EndedOk` if
the mission is `Done` and the last save was read back, otherwise `EndedBad`.

**The serial log** prints `store: saving the maps, the robot stands still` and then
`store: saved in T ms, bytes written N` (or `save FAILED after`).

## Invariants

- Of the old record's bytes (0-67) only the magic is ever written, cleared after a calibration in the
  layout has been read back.
- A block is accepted only with a matching CRC under this layout version; a load never returns part of a
  block.
- A write is started only when the EEPROM is ready, and a read is made only after the last write has
  finished.
- A byte that already holds its value is not written.
- A save is made only with the motors cut and the robot at rest; `RunSave` never writes by itself.
- The mission manager includes nothing from `store/`.

## Status

Host tests only: every block refused when blank, damaged, of another version or at another address; a
saved map and calibration read back identical; the old record moved once and then retired, and kept when
the new block does not take; a save cut at every byte leaving the previous map or the new one whole; a
cell that loses a write once (written again) and for good (the save fails, the older good copy in the
slot is not taken for the new one). The Mega build compiles under
`-Wstack-usage=128`. On the robot (2026-12-09,
[the three trials](../../calibration/2026-12-09-three-trials.md)) the explore run saved both maps and the line,
and the safe and fast runs read them after the board had been powered off and on. Not yet on the robot: the old
calibration's move, the time a map B save takes (#54), and the LED pattern. Section A's path is not stored as a path: map A keeps the map, the
tile the marker was told on ([0031](../decisions/0031-map-a-keeps-the-markers-tile.md)), the way out and the
proved length ([0032](../decisions/0032-prove-section-a-and-stop-on-the-marker-tile.md)). The map A
block holds no other format: a record of format 1 or 2 is refused like any other block of another
format, and map A is then saved again by the next explore run. Tested on the host: the new block
round-trips, the layout is 64 bytes with map A ending where map B begins, an invalidated map B reads
as none while the rest is untouched, map A is saved where Section A ends and not before, and a new map A
never pairs with an old map B (`test_store`, `test_run_save`). Not run on the robot:
the LEDs during the map A save.
