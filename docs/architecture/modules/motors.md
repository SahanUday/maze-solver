# motors

PWM for the two HW-039 / IBT_2 (BTS7960) motor drivers, written straight to the timer registers.

- **Code:** [motors.h](../../../src/hal/motors.h), [motors.cpp](../../../src/hal/motors.cpp),
  [MotorDrive.h](../../../include/motion/MotorDrive.h) (the pure duty split)
- **Tests:** [test_motor_drive](../../../test/unit/test_motor_drive/)

## Interface

| Function | Does |
|---|---|
| `motorsInit()` | pins low, drivers disabled, timers running at duty 0 |
| `motorsEnable(on)` | enable pins; off lets the wheels coast and clears both commands |
| `motorSet(motor, command)` | signed duty in timer counts, clamped to ±`MOTOR_PWM_TOP` (799); positive is forward |

## How it works

| Motor | Forward (RPWM) | Reverse (LPWM) | Enable | Timer |
|---|---|---|---|---|
| Left | D6 `OC4A` | D7 `OC4B` | D8 | 4 |
| Right | D11 `OC1A` | D12 `OC1B` | D10 | 1 |

- Fast PWM mode 14 with `ICRn` = 799 and no prescaler gives 20 kHz: above hearing, below the BTS7960's limit.
- A positive command drives RPWM with LPWM low; a negative one the opposite. `MOTOR_*_INVERT` makes "positive"
  mean "forward" on each side.
- The idle leg is disconnected from its timer, so duty 0 is a true constant low.
- Enabled at duty 0 brakes the wheels; disabled they coast (BTS7960 truth table).

## Design choices

- **Both legs of a motor share one timer**, so a change of direction never straddles two counters.
- **One enable pin per driver** (`R_EN` tied to `L_EN`), so the firmware can cut a motor whatever the PWM says.
- **Duty is in timer counts (0-799)**, not `analogWrite()`'s 0-255. Start-up duties must be measured at 20 kHz.
- Nothing enables the drivers at boot; the run logic does.
