# operator_io

The pins of the operator controls: start button, 4-way DIP switch and two LEDs. What they mean is
[panel](panel.md).

- **Code:** [operator_io.h](../../../src/app/operator_io.h), [operator_io.cpp](../../../src/app/operator_io.cpp)
- **Tests:** none on the host (pins only)

## Interface

| Function | Does |
|---|---|
| `operatorIoInit()` | LEDs as outputs; button and DIP pins as inputs with pull-ups |
| `operatorIoDip()` | bit i set while switch i is on |
| `operatorIoStartButton()` | the raw button: true while pressed |
| `operatorIoTick(nowMs, view)` | shows a `PanelView` on the LEDs |

## Pins

| Control | Pin |
|---|---|
| Start button | D38 |
| DIP 1-4 | D40, D42, D44, D46 |
| Status LED (green) | D22 |
| Error LED (red) | D24 |

This is not time-critical, so it uses the Arduino framework.
