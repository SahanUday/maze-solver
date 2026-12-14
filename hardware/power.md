# Power system

One 3S LiPo feeds the motor drivers directly and the logic through a buck converter. The motors' noise stays
on the 12 V side.

```mermaid
flowchart LR
    bat["3S LiPo<br/>11.1 V, 2200 mAh, 45C"] --> bus["12 V bus"]
    bus --> dl["IBT-2 left<br/>470 uF 50 V"] --> ml["Left motor<br/>0.1 uF across it"]
    bus --> dr["IBT-2 right<br/>470 uF 50 V"] --> mr["Right motor<br/>0.1 uF across it"]
    bus --> buck["LM2596 buck"] --> v5["5 V rail"]
    v5 --> mega["Arduino Mega"]
    v5 --> ir["IR array"]
    v5 --> imu["MPU-6050"]
    v5 --> us["3 x HC-SR04"]
```

- **Two supply levels.** The drivers take 12 V; everything else takes the buck's 5 V, so motor spikes
  do not reach the Mega or the sensors.
- **Bulk capacitors:** 470 uF, 50 V on the power input of each motor driver, to absorb the current spike when
  a motor starts or reverses.
- **Ceramic capacitors:** 104 (0.1 uF) soldered across each motor's terminals, against brush noise.
- The [shield PCB](shield/README.md#power) design adds a switch so the Mega's USB power never joins the buck's 5 V.

## Load

| Part | Qty | Typical | Peak (stall) |
|---|:-:|---|---|
| JGA25-370 motor, 12 V | 2 | 0.30 A each, 0.60 A | 1.50 A each, 3.00 A |
| IBT-2 driver (logic) | 2 | 0.02 A | 0.04 A |
| Arduino Mega 2560 | 1 | 0.08 A | 0.15 A |
| IR array | 1 | 0.10 A | 0.15 A |
| HC-SR04 | 3 | 0.045 A | 0.06 A |
| MPU-6050 | 1 | 0.004 A | 0.005 A |
| **Total** | | **about 0.85 A** | **about 3.4 A** |

Both motors can stall together when the robot reverses, so the 12 V wiring, tracks and connectors are rated
for 5 A: the 3.4 A peak with a safety factor of about 1.5.

## Battery

A competition is three trials of up to 8 minutes: 24 minutes at 0.85 A is 340 mAh. Practice and calibration
on the day have no recharge, and a LiPo should not go below 3.2 V per cell, so the need is well over 1000 mAh.
A **3S 2200 mAh 45C** pack is a common size, so it is cheap and easy to replace.

| Quantity | Value | Why it matters |
|---|---|---|
| Internal resistance | 10 to 18 mohm | Both motors stalling (3.5 A) sags the bus by about 52 mV, so the Mega does not brown out |
| Discharge rate | 0.85 A / 2.2 Ah = 0.38 C | The curve is nearly flat: the bus stays at 11.1 to 12 V, so a given duty gives the same speed all trial |
| Peak current | 2.2 Ah x 45C = 99 A | Far above the 3.5 A needed |
| Buck input | steady | The LM2596 gives a clean 5 V, which the IR array's analog readings depend on |
