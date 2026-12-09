# Tests

Host tests: they run on your PC, with no robot. The robot itself is checked by hand (see
[docs/testing.md](../docs/testing.md), which has the full guide).

## Layout

| Folder | What it holds |
|---|---|
| `unit/` | One header or module per suite, in milliseconds. |
| `support/` | Shared helpers, not suites: `MazeGen.h`, `Seed.h`, `MapCompare.h`, `sim.h` (a two-wheel model for the motion tests), `FakeEeprom.h` (a 4 KB EEPROM that can lose power mid-save or a cell that does not take a write). |

These test logic. There is no simulated robot or arena: driving is checked on the robot
([0043](../docs/architecture/decisions/0043-no-simulated-robot-on-the-host.md)).

One suite is one folder, `test_<name>/test_<name>.cpp`, written with Unity.

## Run

```
pio test -e native                          # everything
pio test -e native -f "unit/test_maze"      # one suite
pio test -e native_san                      # same tests under ASan + UBSan
pio test -e native_cov && scripts/check-coverage.sh
```

Run all three environments before pushing. The scripts' own tests: `python -m unittest discover -s scripts/tests`.

## In CI

| When | What runs |
|---|---|
| Every PR, and every merge to `main` | `native`, `native_san` and `native_cov` (90% line coverage of `include/` and `lib/`), plus lint, the AVR build and the project's checks. `CI gate` must pass to merge. |
| Docs-only PRs | The heavy jobs are skipped. |
| Nightly | Extras: the suites repeated under the sanitizers, firmware builds at other optimisation levels, cppcheck. |

## Add or change a test

- Put it in the suite of the code it covers. Same check with different inputs: one table and a loop, not one test each.
- A new test must fail without the change it guards. Revert the fix, see it fail, put it back.
- Name tests as sentences: `test_a_wall_is_never_erased`.
- A failing seeded run prints its seed, `... [seed 7]`; pass it to `randomMaze` to replay. A suite that seeds needs `void tearDown(void) { seeds::report(); }`.
- A new suite needs no CI change.
