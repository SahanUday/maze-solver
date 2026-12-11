# storage

What the EEPROM keeps between runs: the IR calibration, both maps and the line's shape. The competition allows no
reprogramming between trials, so this is how one run helps the next.

- **Code:** [EepromPort.h](../../../include/store/EepromPort.h), [MapStore.h](../../../include/store/MapStore.h),
  [RunSave.h](../../../include/mission/RunSave.h), [line_cal_store](../../../src/line_cal_store.h),
  [eeprom_avr.h](../../../src/app/eeprom_avr.h)
- **Tests:** [test_store](../../../test/unit/test_store/), [test_run_save](../../../test/unit/test_run_save/),
  against a fake EEPROM

## Layout

| Address | Bytes | Block | Holds |
|---|---|---|---|
| 0 | 68 | old calibration record | moved into the layout once, then retired |
| 128 | 5 | header | magic and layout version |
| 136 | 66 | calibration | white, black and scale per channel |
| 208 | 64 | map A | cells, visited, marker tile, way out, proved length |
| 272, 608 | 335 each | map B, two slots | sequence number, cells, visited, finish, proved length |
| 944 | 75 | line | line profile |
| 1024 | | [run trace](run_trace.md) | the last run's record |

Every block ends in a CRC-16 over its format version, its id and its data. A block is loaded whole or not at
all. Changing one block's format costs only that block.

## When things are saved

```mermaid
flowchart LR
    a["Section A ends"] -->|"invalidate map B,<br/>write map A"| b["finish found"]
    b -->|"map B and line"| c["Section B proved"]
    c -->|map B| d["done"]
```

| Event | Written |
|---|---|
| Explore: Section A ends | map B made unreadable, then map A |
| Explore: finish found | map B (other slot), line |
| Explore: proof ends | map B, unless it would leave no way to the finish |
| Safe run ends | only maps a reading changed, and the line |

## Never lose a good copy

- Map B has two slots: the new one is written beside the newest good one, so a power cut leaves the old or the
  new, never half.
- A new map A first makes map B unreadable, so maps from two different mazes can never pair up.
- Every block is read back and checked; one retry, then the save counts as failed and the LEDs show it.
- Only changed bytes are written (the EEPROM wears out).

## Saving

A byte takes about 3.4 ms to write, so a save can take over a second. The motors are cut first and the robot saves **at rest**, both
LEDs solid. Do not touch it or switch it off then.

## Interface

| Function | Does |
|---|---|
| `storeCheck` | which blocks are good, and map B's newest slot |
| `storeReadMapA`, `MapB`, `Line`, `Calibration` | load a block if good, else change nothing |
| `storeSaveMapA`, `MapB`, `Line`, `Calibration` | write, read back, retry once |
| `runSaveTick`, `runSaveNow` | notice a save is due; do it |

The mission manager includes nothing from `store/`: `RunSave` watches it from outside.
