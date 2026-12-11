# run_trace

A record of the last run, kept in the EEPROM, so a run made with no cable can be read afterwards.

- **Code:** [RunTrace.h](../../../include/store/RunTrace.h), hooked in by
  [telemetry](../../../src/app/telemetry.cpp)
- **Tests:** [test_run_trace](../../../test/unit/test_run_trace/)

## How to read it

Connect after the run: the robot prints the record at boot as `trace,` lines (`trace: none` if empty). The next
run replaces it.

## What is kept

One 13-byte sample every 90 mm of travel, every 300 ms while standing or turning, and one at the end: time,
distance, phase, fault, moves, speed, heading and the three ultrasonic readings. 236 samples fit; after that
the record wraps, so the **end** of a run is always there.

Sampling by distance means two runs line up at the same places on the route.

## How it avoids slowing the robot

```mermaid
flowchart LR
    s["new sample"] --> q["32-byte queue"]
    q -->|"one byte per tick,<br/>only if the chip is free"| e["EEPROM from<br/>address 1024"]
    s -.->|queue full| d["sample dropped"]
```

An EEPROM write takes about 3.4 ms, but the chip does it by itself: the code starts one byte and moves on. It
never waits, unlike a map save ([storage](storage.md)), which needs the robot at rest.
