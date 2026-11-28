# 0026: One EEPROM layout for the calibration and the maps, saved without stopping the run

- **Status:** Accepted
- **Date:** 2026-11-28

## Context

Before this decision the EEPROM held one thing: the IR line calibration, as a struct copied whole to
address 0 with a magic number and an additive checksum (`src/line_cal_store.cpp`). Nothing in the
mission firmware can make a new calibration: CAL mode is #67, and only the bench firmware (open PR #88)
writes one. Losing the stored record would leave the robot unable to follow the line until one of
those is run.

The stored-path run of trials 2 and 3 needs the maps of trial 1
([0017](0017-explore-then-prove-then-run-the-proven-path.md)). Power is cut between runs (batteries are
swapped), and the rules end a run at 8 minutes with a buzzer, so a map saved only at the very end can be
lost. ADR 0017 says to save at the first finish, the moment the run clock stops, and again after the
proof. Whether the robot may keep its own map between trials is not yet answered in writing. Panel
decisions in #64: the RUN switch means "use the stored maps", explore mode overwrites them, and the
status LED goes solid only after the last save has been checked.

Facts about the part (ATmega2560 datasheet; avr-libc 2.0 as built here): 4 KB of EEPROM; a byte takes
about 3.4 ms to write and is good for about 100,000 writes. avr-libc's `eeprom_write_byte()` waits for
the write before it, starts the new one with interrupts held off around the two-instruction unlock, and
returns without waiting for it (read from the library's disassembly). The Arduino `EEPROM.put()` and
`update()` wait on every byte.

The maps (`ExplorerT<N>`, `lib/maze/Maze.h`): one byte a cell (four walls, four "looked at" bits) and
one bit a cell for "visited". Section A's map is 7x7, Section B's 17x17
([0019](0019-section-b-worst-case-map-and-fold-for-planning.md)); the fold of Section B into the real
9x9 is not built (#75).

## Decision

**One layout at fixed addresses, every block checked on its own, written by a writer that never waits.**

- **Where.** A header (magic "MS", layout version) at 128, then the calibration at 136, map A at 208,
  and map B in two slots at 272 and 608; 944 bytes in all. The old record at 0-67 is outside the layout.
- **Each block** is its payload then a CRC-16/CCITT-FALSE of it. The CRC begins with the block's own
  format version and its id, so a block written in another format, or found at another block's address,
  is refused like a damaged one.
- **Two kinds of version.** Each block has a format version, bumped when that block's size or meaning
  changes; only that block is then refused. The header's layout version is bumped only when a block
  moves, and without a good header of this layout version no block is read. Map B is last, so a change
  of its size moves nothing else. A new map format (the fold, #75) must not cost the calibration, which
  the mission firmware cannot make again.
- **Bytes, not structs.** Every value is written byte by byte, low byte first. A struct copied whole
  has the AVR's layout (no padding), which is not the host's, and the host tests would then not test
  what the robot stores.
- **The blocks.**
  - Calibration: the eight whites, blacks and scales of `LineCalibration` (64 bytes).
  - Map A: the 49 cell bytes and 7 visited bytes of Section A's map.
  - Map B: a sequence number, the 289 cell bytes and 37 visited bytes of Section B's map, and the run:
    whether the finish is known, its map tile, and the proved length (0 = not proved). The run is in
    the same block as the map it belongs to, so the two cannot come from different saves.
  - Section B is stored **unfolded**. When the fold (#75) is built it may be stored folded instead, with
    a version bump.
- **Two slots for map B.** A save goes to the slot that does not hold the newest good copy, and a load
  takes the good slot with the later sequence number (compared so that it is right across the wrap
  from 65535 to 0). A save cut by a power-off leaves the one before it. A slot is taken as the newest
  good one only once its save has been read back.
- **The old calibration is moved, then retired.** At boot, with no good calibration block, a good old
  record (magic, checksum, a usable channel) is written into the layout and read back. Only then is the
  old record retired: its two magic bytes are cleared, the rest left as it was. A move cut short leaves
  the old record whole, and the next boot tries again. Any calibration saved and read back
  (`storeSaveCalibrationBlocking()`, the bench's `save` included) retires it the same way, so a
  calibration block lost later is seen as no calibration (walls only, and the panel shows it), not
  silently replaced by an older record. `lineCalLoad()` and `lineCalSave()` keep their names for the
  bench firmware.
- **When the run saves** (`mission/RunSave.h`, watching the mission after each tick; the mission knows
  nothing of the EEPROM):
  - at the first finish (Section B's finish told): map A if Section A was explored in this run, and
    map B with the finish;
  - when the proof ends (`BProve` done): map B again, with the proved length;
  - only in explore mode; a speed-run setting writes nothing.
  A run that skipped Section A leaves the stored map A as it was.
- **The writer** (`store/StoreWriter.h`) encodes the save into a static buffer at the moment of the save
  (the map goes on changing while the robot proves), then, each time it is called: if the last write
  has not finished it returns; otherwise it reads on (at most 64 bytes) and starts at most one write, of
  the first byte that differs. A byte already right is not written. When every byte is right it reads
  them all back; a wrong byte starts the writing once more, and a second miss fails the save.
  `main.cpp` calls it every pass of `loop()` between ticks as well as in the tick, so it writes as fast
  as the chip takes bytes.
- **The panel** shows the heartbeat while a save is being written or waits to be, whatever the mission's
  stage, and "ended badly" if the last save failed. The LED goes solid only after the save is checked.
- **The EEPROM is plugged in** as a struct of three function pointers (`store/EepromPort.h`), like the
  finish source: avr-libc on the robot (`src/app/eeprom_avr.h`), a fake on the host. The pure code is a
  new header folder, `include/store/`, below `mission/`.

## Consequences

- One flipped byte costs one block, not the whole EEPROM: a damaged map A still leaves the calibration
  and map B.
- Firmware from before this decision (such as tag `v0.1-section-a`) reads only the old record: flashed
  onto a robot whose record has been retired, it runs walls only until a calibration is saved its way.
- A map save costs about 455 bytes of RAM (the writer's buffer and state) and about 4.4 KB of flash.
  Static RAM went from 42.4 % to 47.9 %.
- A first-finish save of every byte is about 400 bytes. At 3.4 ms a byte, writing them all takes about
  1.4 s if `loop()` gets back to the writer quickly, and up to about 4 s if it only gets the one call a
  10 ms tick. Bytes that already match cost nothing. On the robot it has not been measured (#54); the
  serial log prints each save's time and the bytes it wrote.
- A save that starts while one is still being written waits for it, and is then encoded from the maps as
  they are then. The end of the proof is the only such case, and the robot stands still by then.
- Nothing reads the maps yet: using them is #65 and #66. The RUN switch is still refused by the panel.
- If the rules turn out to forbid keeping a map between trials, nothing here changes: RUN is simply
  never switched on.
- In the host world, a whole Section B run saves twice, the first while the robot goes on to prove, and
  what is stored is exactly the map and the finish the mission ended with.

## Alternatives considered

- **Keep one struct, add the maps to it.** A whole-struct checksum loses everything to one bad byte, and
  a struct copied whole is not the same bytes on the host.
- **Put the new layout at address 0.** Simpler addresses, but a move cut by a power-off would destroy
  the only calibration while nothing can make a new one.
- **Leave the old record valid after the move.** A fallback if the new block is lost, but one that can
  be months old, and taken without a sign.
- **One version for every block.** The fold's new map B format would then throw away the calibration.
- **Store Section B folded to 9x9 now** (as #63 asks). The fold is #75 and not built; storing the
  unfolded map fits easily (335 bytes of 4 KB), and the version bump is how the format changes later.
- **A save that waits (`EEPROM.put`).** Over a second with the motors unsteered at the start of the
  proof.
- **Hold the robot still until the save is done.** Costs time in the timed run and still needs a writer
  for the save after the proof.
- **Interrupt-driven writing (EE_READY).** As fast as the polled writer called from `loop()`, with an ISR
  and shared state to guard; not needed for a few hundred bytes.
- **One slot for map B.** The save after the proof would overwrite the first-finish save in place, and a
  power-off part-way through would leave neither.
- **The run info in a block of its own.** It could then disagree with the map it describes after a cut.
