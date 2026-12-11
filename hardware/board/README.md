# The robot's board

The Mega is wired to the sensors, drivers and panel through a hand-routed board, etched in house. Its wiring
is the reference for the firmware: [PinMap.h](../../include/spec/pins/PinMap.h) follows it.

![The etched board, copper side, before the parts were fitted](pcb-etched.jpg)

The layout was not drawn in KiCad, so there is no source file here. The [shield](../shield/README.md) is a
separate, earlier design with different pins; do not use its labels to wire the robot.
