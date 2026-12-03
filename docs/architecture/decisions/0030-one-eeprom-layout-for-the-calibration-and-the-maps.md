# 0030: One EEPROM layout for the calibration and the maps, saved with the robot standing still

- **Status:** Accepted
- **Date:** 2026-11-28 (the save reworked 2026-12-03, before merge)

## Context

Before this decision the EEPROM held one thing: the IR line calibration, as a struct copied whole to
address 0 with a magic number and an additive checksum (`src/line_cal_store.cpp`). Nothing in the
mission firmware can make a new calibration: CAL mode is #67, and only the bench firmware (`env:bench`)
writes one. Losing the stored record would leave the robot unable to follow the line until one of
those is run.

The stored-path run of trials 2 and 3 needs the maps of trial 1
([0017](0017-explore-then-prove-then-run-the-proven-path.md)). Power is cut between runs (batteries are
swapped), and the rules end a run at 8 minutes with a buzzer, so a map saved only at the very end can be
lost. ADR 0017 says to save at the first finish and again after the proof. Whether the robot may keep its
own map between trials is not yet answered in writing. Panel decisions in #64: the RUN switch means "use
the stored maps", explore mode overwrites them, and the LEDs say when the save is done.

Facts about the part (ATmega2560 datasheet, Table 2 p. 24; avr-libc 2.0 as built here): 4 KB of EEPROM; a
byte takes about 3.4 ms to write and is good for about 100,000 writes. avr-libc's `eeprom_write_byte()`
waits for the write before it, starts the new one with interrupts held off around the two-instruction
unlock, and returns without waiting for it (read from the library's disassembly). The Arduino
`EEPROM.put()` and `update()` wait on every byte.

The maps (`ExplorerT<N>`, `lib/maze/Maze.h`): one byte a cell (four walls, four "looked at" bits) and
one bit a cell for "visited". Section A's map is 7x7, Section B's 17x17
([0019](0019-section-b-worst-case-map-and-fold-for-planning.md)); the fold of Section B into the real
9x9 is not built (#75).

## Decision

**One layout at fixed addresses, every block checked on its own and read back after it is written,
saved with the robot standing still and the LEDs saying so.**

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
  - Map A has no run yet: Section A does not prove its path (`AProve`, #62) and the mission does not
    record the marker's tile. When #62 does, the marker tile and the proved length go into map A's block
    with a bump of `STORE_MAP_A_FORMAT`, and trials 2 and 3 plan their way through Section A from it.
- **Two slots for map B.** A save goes to the slot that does not hold the newest good copy, and a load
  takes the good slot with the later sequence number (compared so that it is right across the wrap
  from 65535 to 0). A save cut by a power-off leaves the one before it. A slot is taken as the newest
  good one only once its save has been read back.
- **Every block is read back.** After a block's bytes are written (the CRC last) it is read again and
  must match the CRC that was written, not merely carry some valid CRC: a write that never reached the
  chip would otherwise read back as the older good copy it was meant to replace. A miss is written once
  more; a second miss fails the save, and the run then ends as "ended badly" on the panel.
- **The old calibration is moved, then retired.** At boot, with no good calibration block, a good old
  record (magic, checksum, a usable channel) is written into the layout and read back. Only then is the
  old record retired: its two magic bytes are cleared, the rest left as it was. A move cut short leaves
  the old record whole, and the next boot tries again. Any calibration saved and read back
  (`storeSaveCalibration()`, the bench's `save` included) retires it the same way, so a calibration
  block lost later is seen as no calibration (walls only, and the panel shows it), not silently replaced
  by an older record. `lineCalLoad()` and `lineCalSave()` keep their names for the bench firmware.
- **When the run saves** (`mission/RunSave.h`, watching the mission after each tick; the mission knows
  nothing of the EEPROM):
  - at the first finish (Section B's finish told): map A if Section A was explored in this run, and
    map B with the finish;
  - when the proof ends (`BProve` done): map B again, with the proved length;
  - only in explore mode; a speed-run setting writes nothing.
  A run that skipped Section A leaves the stored map A as it was.
- **The save waits for the chip, with the robot standing still.** `RunSave` only says a save is due;
  `main.cpp` then cuts the motors (`motorsEnable(false)` zeroes both PWM duties: a duty left on the
  pins would go on driving through the wait), writes every byte that differs, waits for each, reads
  the blocks back, and lets the next tick carry on. About 400 bytes at 3.4 ms is under 1.4 s for the
  first save; the second writes map B into the other slot, about 1.1 s, and bytes that already match
  cost nothing.
- **The LEDs.** While it waits, `main.cpp` hangs a hook on the port (`EepromPort::idle`, called on every
  wait for a byte) that shows `PanelRun::Saving`: both LEDs blink fast, taking turns. No other panel
  state does that. It means: do not touch the robot, do not switch it off. The DIP bank is read only
  while the run waits for its start and the start press is used up by then, so a switch moved or a
  button pressed during a save changes nothing; the only thing that can spoil one is the power.
- **The EEPROM is plugged in** as a struct of function pointers (`store/EepromPort.h`), like the finish
  source: avr-libc on the robot (`src/app/eeprom_avr.h`), a fake on the host. The pure code is a new
  header folder, `include/store/`, below `mission/`.

### Why a save that waits, and not one spread over ticks

The first version of this decision wrote the save a byte at a time between ticks, so that the robot
never stopped. That was set aside after reading what the stop would cost and what it would take:

- **It costs no time that counts.** The race clock stops when the robot enters the FINISH tile, and time
  after it "does not count toward the official run" (rules p. 5, quoted in 0017). The robot has also
  stopped on the tile when the finish is told (`BExplore` ends with `ExploreStatus::Stopped`, the proof
  begins on the next tick), and at the end of the proof it stands still anyway. ADR 0017's own reason to
  save at the finish is the 8-minute buzzer, not the clock.
- **The loop can stand still for a second.** The heading integrates a fixed 10 ms per call, not the time
  between calls (`headingUpdate`, `CONTROL_LOOP_PERIOD_MS`); the scheduler resyncs after a late tick
  instead of bursting (`tickDue`); the encoders and the ultrasonic echoes are timed in interrupts; the
  mission counts ticks, not milliseconds. The gyro is already read blocking for 1.4 s at boot. A robot at
  rest loses nothing. In the host world, the robot is under 1 mm from where it would stop if its motors
  were cut at each save (the Section B integration test checks it): the wheels are still turning at 6-8
  mm/s when the tile is reported, and coasting from that is 0.1 mm.
- **It is the safer time to write.** Writing byte by byte while the motors run puts the EEPROM writes on a
  supply that the motors load and dip, and a write at low supply can leave a wrong byte; with the motors
  cut the supply is at its quietest. The read-back catches what it does not prevent.
- **It is far less to build and keep.** The spread-out writer needed a 398-byte buffer (the map goes on
  changing while the robot proves, so it had to be copied), a state machine with a cursor, regions and a
  retry, a "save pending" state in `RunSave`, a panel state that depended on it, and a call from every
  pass of `loop()`. The static RAM it cost was 455 bytes; what is left costs 25. The save is now a
  function that returns true or false.

## Consequences

- One flipped byte costs one block, not the whole EEPROM: a damaged map A still leaves the calibration
  and map B.
- Firmware from before this decision (such as tag `v0.1-section-a`) reads only the old record: flashed
  onto a robot whose record has been retired, it runs walls only until a calibration is saved its way.
- The robot stands still about a second at the first finish and again at the end of the proof. The time
  is a calculation from the datasheet's byte time; on the robot it has not been measured (#54), and the
  serial log prints each save's time and the bytes it wrote.
- A save cut by a power-off leaves the previous map B, or none if it was the first; map A has one slot,
  so a cut during its write loses the stored map A (it is saved only when Section A was explored in this
  run, and the run that explores it has the map in memory for the proof).
- Nothing reads the maps yet: using them is #65 and #66. The RUN switch is still refused by the panel.
- Section A's path to the marker is not proved yet (#62), so what trials 2 and 3 get from map A is the
  map the first trial built, not a proved shortest path. Storing the marker tile and the proved length
  is a format bump of map A's block when #62 gives them.
- If the rules turn out to forbid keeping a map between trials, nothing here changes: RUN is simply
  never switched on.
- In the host world, a whole Section B run saves twice, once on the finish tile and once when the proof
  ends, and what is stored is exactly the map and the finish the mission ended with.
- The Mega build: static RAM +25 bytes and flash +4.0 KB over the main it was merged with.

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
- **A save spread over the ticks, the robot never stopping** (the first version of this decision, with a
  non-blocking writer called from `loop()`). Set aside for the reasons above: the stop costs nothing that
  counts, and the writer cost 455 bytes of RAM, a state machine and a pending state to avoid it.
- **`EEPROM.put()` on the Arduino library, with the motors as they are.** The same wait, but with the
  duty left on the pins, and no read-back.
- **Interrupt-driven writing (EE_READY).** An ISR and shared state to guard, for a few hundred bytes.
- **One slot for map B.** The save after the proof would overwrite the first-finish save in place, and a
  power-off part-way through would leave neither.
- **The run info in a block of its own.** It could then disagree with the map it describes after a cut.
