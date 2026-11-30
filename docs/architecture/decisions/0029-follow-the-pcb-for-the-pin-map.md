# 0029: Follow the PCB for the pin map

- **Status:** Accepted
- **Date:** 2026-11-30

## Context

The robot is now wired through a PCB that the Arduino Mega plugs into. The board was routed by
hand and puts several signals on pins other than the ones `spec/pins/PinMap.h` assumed. The robot
is being assembled on that board, so the firmware has to follow the copper:

| Signal | Before | On the PCB |
|---|---|---|
| Left encoder A / B | D2 / D3 (`PE4`/`PE5`, `INT4`/`INT5`) | D19 / D18 (`PD2`/`PD3`, `INT2`/`INT3`) |
| Right encoder A / B | D19 / D18 (`PD2`/`PD3`, `INT2`/`INT3`) | D2 / D3 (`PE4`/`PE5`, `INT4`/`INT5`) |
| Ultrasonic triggers front / left / right | 30 / 32 / 34 (`PC7`/`PC5`/`PC3`) | 31 / 33 / 35 (`PC6`/`PC4`/`PC2`) |
| Ultrasonic echoes front / left / right | A10 / A11 / A12 (`PK2`/`PK3`/`PK4`) | A10 / **A12** / **A11** (`PK2`/`PK4`/`PK3`) |
| DIP switch positions 1-4 | 40 / 41 / 42 / 43 | 40 / 42 / 44 / 46 |
| Status LED (green) / error LED (red) | 26 / 27 | 22 / 24 |

The encoder swap is a fit choice, not a routing error: the two headers are identical (VCC, A, B,
GND), and the encoder cables fit better that way round: left on the D18/D19 header, right on
D2/D3.

Everything else is unchanged: motors (6/7/8 left, 11/12/10 right), I2C (20/21), IR array (A0-A7,
emitter 36), start button (38).

The left and right echoes are crossed relative to their triggers: the left sensor fires on 33 and
answers on A12, the right fires on 35 and answers on A11. This was found on the assembled robot, not
read from the layout (see Consequences).

## Decision

`PinMap.h` takes the pins the PCB has, and the two register-level drivers that hand-map their pins
follow:

- `encoders.cpp`: the left count reads `PIND` and is fed by `INT2`/`INT3`; the right count reads
  `PINE` and is fed by `INT4`/`INT5`.
- `ultrasonic.cpp`: the trigger bits are `PC6`/`PC4`/`PC2` and the echo bits `PK2`/`PK4`/`PK3`.

`operator_io` uses the Arduino framework (decisions/0001), so it follows `PinMap.h` with no change.

This amends the encoder rows of decisions/0002 and the trigger pins of decisions/0007. Every rule
those records give still holds: each encoder's A and B share one port with A on the lower bit, the
encoders keep all four of `INT2`-`INT5`, the triggers stay on `PORTC`, written
read-modify-write because `PC1` is the IR emitter, and the echoes stay on `PORTK` (`PCINT18`-`20`).

## Consequences

- `ENC_R_INVERT` becomes `true`. Turned forward by hand, the left count rose (+725) and the right
  fell (-1768): the PCB lands the right encoder's A and B the other way round. `ENC_L_INVERT` stays
  `false`. After the fix the right counted +2011 forward. The motors were re-checked with the
  wheels lifted (duty 300 for 800 ms): left +1294 / -1278, right +1207 / -1230 forward / reverse,
  so `MOTOR_*_INVERT` stand, and the right LPWM wire and both EN bridges work.
- The PCB has two routing gaps that are fixed with wire, not code: the right motor's LPWM (header
  pin 2) has a jumper wire to D12, and each driver's `R_EN` and `L_EN` are bridged on the header so
  the single EN pin (D8 left, D10 right) reaches both.
- Checked on the assembled robot (2026-11-30) with the HAL drivers and the motors held off: both
  encoders count, all three sonars follow a barrier (front 31/A10; left 33/A12 at 10 and 20 cm;
  right 35/A11 at 10 cm), IR A0-A7, the IMU, the start button on 38, the DIP positions on
  40/42/44/46 and the LEDs on 22/24 all respond. The trigger, operator and indicator pins are
  tagged `[FIXED]`. The sonar offsets (`US_OFFSET_*_MM`) were not re-measured: the left read 40 mm
  long at 10 cm and 16 mm long at 20 cm against a hand-held barrier.

## Alternatives considered

- **Cut and re-wire the PCB to the old map.** More hand wiring on a finished board, for no gain:
  the new pins keep every port and interrupt rule.
- **Swap the encoder cables rather than the firmware.** They fit worse that way round.
