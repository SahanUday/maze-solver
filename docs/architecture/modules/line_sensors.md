# line_sensors

Reads the 8-channel analog IR array under the front of the robot.

- **Code:** [line_sensors.h](../../../src/hal/line_sensors.h),
  [line_sensors.cpp](../../../src/hal/line_sensors.cpp)
- **Tests:** none on the host (hardware only); what the counts mean is tested in [line_sense](line_sense.md)

## Interface

| Function | Does |
|---|---|
| `lineSensorsInit()` | takes over the ADC and `PORTF`, turns the emitters on |
| `lineSensorsRead(counts)` | one 10-bit reading per channel; index 0 = D1; lower = more reflected light. About 240 µs |

## Wiring

D1-D8 go to A0-A7 (`ADC0`-`ADC7`), the emitter enable `IR` to pin 36 (high = on). Each output is a
phototransistor with a pull-up on the board: about 1020 counts with nothing in range, lower over white.

## Design choices

- **Analog, not digital.** The outputs look digital but are not: with a digital read, black and white look the
  same at the mounting height. The ADC sees the difference, and each channel can be calibrated.
- **ADC clock 500 kHz** (prescaler 32): as accurate as the Arduino default and a whole sweep takes 242 µs
  instead of about 1.8 ms at the Arduino default
  with a dummy conversion.
- **No interpretation in the driver.** Thresholds and calibration are in [line_sense](line_sense.md).
- The Mega's pull-ups stay off and the digital input buffers are disabled, so neither shifts the readings.
- Every conversion selects its channel completely, so an `analogRead()` elsewhere cannot redirect the sweep.

## Limits

- The counts depend on the supply voltage: the array and the Mega must share one 5 V rail.
- There is no ambient-light rejection.
