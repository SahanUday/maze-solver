# run_trace

A record of the last run, kept in the EEPROM so a run made with no cable can be read afterwards.
Pure logic in `include/store/RunTrace.h`; the hooks in `src/app/telemetry.cpp` (`telemetryTrace`,
`telemetryTraceDump`) and `src/main.cpp`; tests in `test/unit/test_run_trace/` against the fake
EEPROM. It lies past the maps' layout ([storage](storage.md)) and touches none of it.

## How it works

- From `TRACE_ADDR` (1024): a 4-byte header (magic, format, run id), then 13-byte samples one after
  the other, `TRACE_RECORDS_MAX` (236) of them. A full region goes round again from the first, so the
  end of a run is always kept; the reader starts at the oldest, where the time steps back.
- A sample every `TRACE_EVERY_MM` (90 mm) of odometer while the run goes, every `TRACE_IDLE_MS`
  (300 ms) while the distance does not move (standing, or turning on the spot), and one at the end:
  the odometer from the run's start, the time it was reached at (10 ms), phase and fault (4 bits each),
  moves, speed
  (8 mm/s), heading (degrees) and the three ultrasonic readings (4 mm), with the run's id. By
  distance, so two runs line up at the same place on the route. A longer earlier run's leftover
  samples carry another id, so they are not read.
- A map save waits for the chip and needs the robot at rest; this cannot. The EEPROM starts a byte
  write and lets the CPU go on, so the writer queues the sample and starts one byte's write a tick
  when `ready()` says the chip is free, never waiting (`runTraceDrain`). A sample that finds the
  queue full is dropped and counted. At 650 mm/s the samples need 94 bytes a second of the 100 a tick can
  start.
- At boot `telemetryTraceDump` prints the record as `trace,` lines (or `trace: none`) before anything
  else in the run. The next run's start replaces it.

## Status

Format 2 recorded the competition rehearsal of 2026-12-09. The 4-bit phase and the going round are
host-tested only.
