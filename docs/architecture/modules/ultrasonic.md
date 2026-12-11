# ultrasonic

Wall distance from three HC-SR04 sensors (front, left, right) without ever blocking the control loop.

- **Code:** [ultrasonic.h](../../../src/hal/ultrasonic.h), [ultrasonic.cpp](../../../src/hal/ultrasonic.cpp),
  [UltrasonicMath.h](../../../include/sense/UltrasonicMath.h) (ticks to mm)
- **Tests:** [test_ultrasonic](../../../test/unit/test_ultrasonic/)

## Interface

| Function | Does |
|---|---|
| `ultrasonicInit()` | pins, Timer 5, pin-change interrupt |
| `ultrasonicUpdate()` | once per tick: moves the round-robin on |
| `ultrasonicDistanceMm(sensor)` | latest distance |
| `ultrasonicValidMask()` | one bit per sensor; the distance means something only if its bit is set |

## How it works

| Sensor | Trigger | Echo |
|---|---|---|
| Front | 31 `PC6` | A10 `PK2` |
| Left | 33 `PC4` | A12 `PK4` |
| Right | 35 `PC2` | A11 `PK3` |

```mermaid
sequenceDiagram
    participant D as driver
    participant S as sensor
    participant I as PCINT2 interrupt
    D->>S: 10 us pulse on trigger
    S->>I: echo rises, save TCNT5
    S->>I: echo falls, save TCNT5
    D->>D: next update: ticks to mm
```

One sensor fires in each 20 ms slot, so each is read every 60 ms:

```
t (ms)   0      20     40     60     80
         front  left   right  front  left
```

The conversion is integer: `mm = ticks x 343 / 4000` (0.5 µs ticks, speed of sound at 20 °C), plus the
sensor's mounting offset.

## Design choices

- **Interrupts, not `pulseIn()`.** With no echo a module holds its pin high for about 71 ms: seven control
  ticks.
- **Echoes on `PORTK`**, because `PORTC` (the triggers' port) has no pin interrupts at all. The mask register
  admits only the sensor that is ranging, so a late edge from another one is never seen.
- **Give up at `US_RANGE_CAP_MM`** (2500 mm), farther than any sightline in the arena, instead of waiting for the
  module's own timeout.
- **Silence is not a distance.** No echo clears the valid bit. A wall angled more than about 15° reflects the
  sound away, so silence can never mean "nothing is there".
- **Offsets are applied once, in the driver** (`US_OFFSET_*_MM` in
  [Robot.h](../../../include/spec/measurements/Robot.h)), so every user sees the same number. The front is
  measured from the wheel axle, the sides from the centre line.

## Limits

- After a miss the module is still busy when its next slot comes, so that reading is skipped as well.
- The beam is a cone about 15° wide: the sensor reports the nearest thing in a patch, not a point.
- The temperature is not compensated (about 1.8 % long at 30 °C).
