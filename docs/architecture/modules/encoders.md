# encoders

Counts the two JGA25-370 Hall encoders, 4x decoded, in interrupts.

- **Code:** [encoders.h](../../../src/hal/encoders.h), [encoders.cpp](../../../src/hal/encoders.cpp),
  [Quadrature.h](../../../include/sense/Quadrature.h) (the pure decode)
- **Tests:** [test_quadrature](../../../test/unit/test_quadrature/)

## Interface

| Function | Does |
|---|---|
| `encodersInit()` | pins as inputs with pull-ups, edge interrupts on, counts zeroed |
| `encodersRead(left, right)` | atomic copy of both signed 32-bit counts, once per tick into `RobotState` |

## How it works

| Encoder | A / B | Port | Interrupts |
|---|---|---|---|
| Left | D19 / D18 | `PD2` / `PD3` | `INT2` / `INT3` |
| Right | D2 / D3 | `PE4` / `PE5` | `INT4` / `INT5` |

Every edge of either channel runs the same short interrupt: read the port once as `(B<<1)|A`, add
`quadratureDelta(previous, current)` to the count, keep the new state.

```mermaid
stateDiagram-v2
    direction LR
    s00: 00
    s01: 01
    s11: 11
    s10: 10
    s00 --> s01: +1
    s01 --> s11: +1
    s11 --> s10: +1
    s10 --> s00: +1
```

Going round the other way counts -1. `ENC_L_INVERT` and `ENC_R_INVERT` make forward count up on both sides.

## Design choices

- **A and B of one encoder share a port**, A on the lower bit, so one read never mixes two instants.
- **4x decoding** (every edge of both channels): 898 counts per wheel turn, about 0.23 mm per count.
- **A two-step jump counts 0.** A missed edge has no direction, so nothing is guessed.
- Speed is not measured here: [odometry](odometry.md) derives it from the counts.
