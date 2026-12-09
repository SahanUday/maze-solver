# Tests

Host tests: they run on your PC, with no robot. The robot itself is checked by hand (see
[docs/testing.md](../docs/testing.md), which has the full guide).

## Layout

| Folder | What it holds |
|---|---|
| `unit/` | One header or module per suite, in milliseconds. |
| `support/` | Shared helpers, not suites: `Calibration.h`, `MazeGen.h`, `Seed.h`, `MapCompare.h`, `sim.h` (a two-wheel model for the motion tests), `FakeEeprom.h` (a 4 KB EEPROM that can lose power mid-save or a cell that does not take a write). |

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

## What a test is for

A test earns its place by failing when a behaviour breaks, and by staying quiet otherwise. Every
test costs build time, reading and upkeep, so keep the smallest set that gives the protection.

**Test**
- A decision the code makes for given inputs: what it returns, stores or commands.
- The edges of a rule: the boundary, either side of it, and the input it must refuse.
- Anything that is expensive to find on the robot: the maze logic, the stored data, the safety stops.
- A bug that happened, as one more case where that code is already tested.

**Do not test**
- How the code works inside. A refactor with the same behaviour must leave the tests passing.
- That a constant has its value, or that a default equals the spec: it only repeats the source.
- A tuned number. Build the parameters in the test, so that tuning on the robot never fails a test.
- Motion on the real floor. That is the robot's job.

## Add or change a test

1. Look first: is there a test of this code to extend? A helper in the suite or in `support/`?
2. Add the case to that test. A new suite is only for a new module.
3. Same check with different inputs: one table and one loop, with a message that says which row failed.
4. See it fail: revert the fix (or break the line), run, put it back. A test that cannot fail protects nothing.
5. When behaviour is removed, remove its test.

When a test fails, decide which is wrong, the code or the test, and fix that one. Do not loosen a
bound, skip a case or special-case an input to make it pass.

- Name tests as sentences: `test_a_wall_is_never_erased`.
- No wall clock and no unseeded randomness. A failing seeded run prints its seed, `... [seed 7]`; pass
  it to `randomMaze` to replay. A suite that seeds needs `void tearDown(void) { seeds::report(); }`.
- The expected value is written down, not computed by repeating the code under test.
- A new suite needs no CI change.
