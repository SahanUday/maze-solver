# encoders

JGA25-370 quadrature encoders, 4x decoded. Code: `src/hal/encoders.{h,cpp}`,
pure decode in `include/sense/Quadrature.h`. Decisions:
[0002](../decisions/0002-drive-and-sensing-hardware-allocation.md),
[0003](../decisions/0003-four-x-quadrature-decoding.md),
[0029](../decisions/0029-follow-the-pcb-for-the-pin-map.md).

## Interface

- `encodersInit()` - pins to input + pull-up, edge interrupts on, counts zeroed.
- `encodersRead(left, right)` - atomic snapshot of both signed `int32_t` counts.
  Called once per tick from `readSensors()` into `RobotState`.

## How it works

Left = D19/D18 (INT2/INT3), right = D2/D3 (INT4/INT5), A on the lower port bit
([0029](../decisions/0029-follow-the-pcb-for-the-pin-map.md): the PCB's headers).
All four vectors do the same thing: snapshot the motor's port bits as
`(B<<1)|A`, add `quadratureDelta(lastState, state)` to the count, store the new
state. `+` means A leads B; `ENC_L_INVERT` / `ENC_R_INVERT` flip it per side.

## Invariants

- A two-state jump counts 0 (not a guess); the next legal step resumes counting.
- The counts are the only encoder data - speed is derived by the control layer
  from count deltas per tick.

## Status

Compiles; the decode logic is covered by `test/unit/test_quadrature` on the host.
Verified on hardware by hand rotation on both encoders: both channels toggle,
the count rises and falls with direction, reverses cleanly, and the count
agrees with the pin state on every sample checked (no lost counts at hand
speed).

On the PCB (2026-11-30, [0029](../decisions/0029-follow-the-pcb-for-the-pin-map.md)): both count
by hand on the swapped pins; the right needed `ENC_R_INVERT = true`.

Still to check: behaviour at motor speed (no phantom counts with the drivers
running), counts per revolution (gear ratio and wheel size are unmeasured), and
which direction is wheel-forward on the assembled robot (`ENC_*_INVERT`).
