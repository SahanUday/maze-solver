# storage

What the EEPROM keeps between power-ups: the IR line calibration, Section A's map and Section B's map
with the run's finish. Pure logic in `include/store/` (`EepromPort.h`, `MapStore.h`, `StoreWriter.h`)
and `include/mission/RunSave.h`; the robot's EEPROM in `src/app/eeprom_avr.h`; the calibration's own
way in for `main.cpp` and the bench firmware in `src/line_cal_store.*`. Tests in `test/unit/test_store/`,
`test/unit/test_run_save/`, `test/integration/test_run_loop/` and `test/integration/test_section_b/`,
against a fake EEPROM (`test/support/FakeEeprom.h`). Why it is built this way:
[0026](../decisions/0026-one-eeprom-layout-for-the-calibration-and-the-maps.md).

## The layout

| Address | Bytes | Block | Payload |
|---|---|---|---|
| 0 | 68 | old calibration record | read to move it into the layout, then retired (magic cleared) |
| 128 | 5 | header | magic `0x4D53` ("MS"), layout version (`STORE_LAYOUT_VERSION`, 1) |
| 136 | 66 | calibration | `white[8]`, `black[8]` (2 bytes each), `scale[8]` (4 bytes each) |
| 208 | 58 | map A | 49 cell bytes, 7 visited bytes of the 7x7 map |
| 272, 608 | 335 each | map B, slots 0 and 1 | sequence number (2), 289 cell bytes, 37 visited bytes of the 17x17 map, then the run: finish known (1), finish tile (2), proved length (2) |

Every value is low byte first. Each block ends with a CRC-16/CCITT-FALSE (polynomial `0x1021`, from
`0xFFFF`) over the block's format version, its id (header 1, calibration 2, map A 3, map B 4 and 5) and
the payload, low byte first. The formats are `STORE_CAL_FORMAT`, `STORE_MAP_A_FORMAT` and
`STORE_MAP_B_FORMAT` (all 1; the header's is the layout version): a change inside one block bumps its
format and costs only that block. `STORE_LAYOUT_VERSION` is bumped only when a block moves, and then
every block is refused. The addresses and sizes are `constexpr` in `MapStore.h`, with
`static_assert`s that no block overlaps another or the old record, and that the layout fits
`EEPROM_BYTES` (`spec/fixed/Hardware.h`).

## Interface

- `EepromPort` - `read(ctx, addr)`, `write(ctx, addr, value)` (starts a write and returns), `ready(ctx)`
  and their context. `eepromAvrPort()` is the robot's.
- `storeCheck(port)` - a `StoreStatus`: which blocks are good, and map B's newest good slot (-1 if none)
  and its sequence number. Without a good header of this version, none is.
- `storeReadCalibration(port, cal)`, `storeReadMapA(port, map)`, `storeReadMapB(port, map, run)` - the
  block into the robot's own types if it is good; false, and nothing changed, if not. A map read back
  stands on its start tile facing North, as a new one does.
- `storeLoadCalibration(port, cal, migrated)` - the calibration at boot: the block, else the old record
  moved into the layout and read back (`migrated`).
- `storeSaveCalibrationBlocking(port, cal)` - header and calibration, waiting for each byte, then read
  back; if right, the old record is retired. For boot and the bench only.
- `StoreWriter` - `storeWriterClear()`, `storeWriterAdd(w, addr, len)` (room to encode into),
  `storeWriterStart()`, then `storeWriterTick(w, port)` until `SaveState::Verified` or `Failed`.
- `RunSave` - `runSaveInit(rs, port, status)`, `runSaveArm(rs, explore)`, `runSaveTick(rs, mission)`
  after each mission tick, `runSaveService(rs)` as often as wanted, `runSaveBusy()`, `runSaveFailed()`.
- `RunLoop` ([run_loop](run_loop.md)) holds a `RunSave`: `runLoopSetStore()`, `runLoopService()`, and
  `runLoopPanelRun()`, the run as the panel shows it.

## How it works

**At boot** `main.cpp` loads the calibration (`lineCalLoad()`, moving the old record if needed), then
`storeCheck()`s the layout and hands the result to the run loop. It prints whether each map is kept.
Nothing reads the maps yet (#65, #66).

**During a run** `runSaveTick()` watches the mission. When Section B's finish is first told it saves map
A (if Section A's start tile was visited in this run) and map B with the finish; when `BProve` ends it
saves map B again with the proved length. Each event saves once, only in a run armed by explore mode.
Map B goes to the slot that does not hold the newest good copy, with the next sequence number; that slot
becomes the newest good one once its save is read back.

**A save** is encoded into the writer's buffer (the header, map A if due, the map B slot) at the moment
it starts. Each `storeWriterTick()` returns at once if the EEPROM is busy; otherwise it reads on, at most
`STORE_WRITER_READS_PER_TICK` (64) bytes, and starts at most one write, of the first byte that differs.
When every byte matches it reads them all back; a mismatch starts the writing once more
(`STORE_WRITER_TRIES`, 2) and then fails. A save due while another is being written waits for it.
`main.cpp` calls `runLoopService()` every pass of `loop()` between ticks, and the tick calls it too.

**The panel** ([panel](panel.md)) shows the heartbeat while a save is being written or waits to be,
whatever the mission's stage; after it, `EndedOk` if the mission is `Done` and the save was read back,
otherwise `EndedBad`.

**The serial log** prints `store: saving the maps` when a save begins and
`store: saved in T ms, bytes written N` (or `save FAILED`) when it ends; two saves back to back are one
pair of lines.

## Invariants

- Of the old record's bytes (0-67) only the magic is ever written, cleared after a calibration in the
  layout has been read back.
- A block is accepted only with a matching CRC under this layout version; a load never returns part of a
  block.
- A write is started only when the EEPROM is ready; the writer never waits.
- A byte that already holds its value is not written.
- The mission manager includes nothing from `store/`.

## Status

Host tests only: every block refused when blank, damaged, of another version or at another address; a
saved map and calibration read back identical; the old record moved once and then retired; a save cut
at every byte leaving the previous map or the new one whole; a whole Section B run in the host world
saving at the finish and after the proof. The Mega build compiles under `-Wstack-usage=128`. Not yet on
the robot: the old calibration's move, the time a save takes (#54), and a power cycle keeping the
calibration and the maps (T10). Section B cannot reach its finish on the robot until #60 and #69.
