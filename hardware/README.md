# Hardware

![The robot, from above and in front (CAD)](cad/top.png)

## What the robot is made of

| Part | Details |
|---|---|
| Controller | Arduino Mega 2560 |
| Drive | 2 x JGA25-370 12 V motors with Hall encoders, 2 x IBT-2 (BTS7960) drivers, 65 mm wheels, 170 mm track |
| Walls | 3 x HC-SR04 ultrasonic sensors: front, left, right |
| Line and floor | 8-channel analog IR array, 86 mm ahead of the wheel axle |
| Heading | MPU-6050 gyroscope and accelerometer |
| Power | 3S 2200 mAh LiPo, LM2596 buck converter to 5 V ([power](power.md)) |
| Operator | start button, 4-way DIP switch, status and error LEDs |

Dimensions the firmware uses are in [Robot.h](../include/spec/measurements/Robot.h); the pins are in
[PinMap.h](../include/spec/pins/PinMap.h).

## What is in this folder

| Path | Holds |
|---|---|
| [power.md](power.md) | the power circuit, the load and why this battery |
| [board/](board/README.md) | the board the robot is wired on |
| [shield/](shield/README.md) | a KiCad shield PCB for the Mega, designed for an earlier pin map |
| [cad/](cad/) | SolidWorks views of the robot and the screenshots its dimensions were measured from |

## The CAD model

| Front | Left | Right |
|---|---|---|
| ![front](cad/front.png) | ![left side](cad/left-side.png) | ![right side](cad/right-side.png) |

[cad/measurements/](cad/measurements/) holds 12 screenshots of the model. The dimensions of the wheels, the sensors and
the IR array are the labels on each picture.
