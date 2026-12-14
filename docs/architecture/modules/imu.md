# imu

The MPU-6050 gyro and accelerometer over I2C. The driver returns raw counts only; [heading](heading.md) turns
them into an angle and [perception](perception.md) into an incline.

- **Code:** [imu.h](../../../src/hal/imu.h), [imu.cpp](../../../src/hal/imu.cpp)
- **Tests:** none on the host (hardware only)

## Interface

| Function | Does |
|---|---|
| `imuInit()` | frees a stuck bus, starts I2C, checks the chip and configures it; tries twice. False if absent. Blocks 30-60 ms |
| `imuRead(out)` | one burst read into `ImuRaw` (accel, temperature, gyro). False leaves `out` unchanged. About 0.4 ms |

It is the one driver whose device can simply be missing, so both calls report failure. Without a gyro the run
does not start.

## Configuration

| Register | Value | Meaning |
|---|---|---|
| `PWR_MGMT_1` | `0x01` | wake up (it boots asleep), use the gyro's clock |
| `CONFIG` | `0x04` | 20 Hz low-pass filter, 1 kHz sampling |
| `GYRO_CONFIG` | `0x08` | ±500 °/s, 65.5 counts per °/s |
| `ACCEL_CONFIG` | `0x00` | ±2 g, 16384 counts per g |
| `SMPLRT_DIV` | `0x00` | keep 1 kHz |

SCL is D21, SDA is D20, address `0x68`, bus at 400 kHz.

## Design choices

- **`Wire.h` instead of registers.** The driver is a few writes and one read, and not in a tight loop.
- **The AVR's pull-ups are switched off** after `Wire.begin()`: the chip's pins are not 5 V tolerant, and the
  breakout has its own pull-ups to 3.3 V.
- **One 14-byte read**, so all values belong to the same sample.
- **The chip samples at 1 kHz, the loop reads at 100 Hz**, so no sample is read twice (an integrator would turn
  duplicates into heading error).
- **Timeout of 3 ms** on every transfer, so a pulled wire cannot hang the loop with the motors running.
- **Stuck-bus recovery.** A reset in the middle of a transfer leaves the chip holding the bus. `imuInit()`
  clocks it free first. Without this, 124 of 859 test restarts failed; with it, none of 743.

## Mounting

Mounted flat and rigid. Z is the yaw axis, Y points to the rear. The measured values (axis, signs, 1 g on this
unit, level reading) are in [Robot.h](../../../include/spec/measurements/Robot.h), and the measurements behind
them in [the calibration note](../../calibration/gyro-and-accelerometer-compact-chassis.md).
