# panel

The operator controls: what the DIP switch means, when a run may start and what the two LEDs show.

- **Code:** [PanelMode.h](../../../include/panel/PanelMode.h), [PanelStart.h](../../../include/panel/PanelStart.h),
  [PanelLeds.h](../../../include/panel/PanelLeds.h)
- **Tests:** [test_panel](../../../test/unit/test_panel/)
- **Settings:** [Panel.h](../../../include/spec/tuning/Panel.h); pins in [operator_io](operator_io.md)

The panel knows nothing about the mission: it is pure functions of switches, button and time, and
[main.cpp](../../../src/main.cpp) connects the two.

## DIP switch

| 1 RUN | 2 FAST | 3 CAL | 4 reserved | Mode |
|---|---|---|---|---|
| off | any | off | off | Explore |
| on | off | off | off | Safe run |
| on | on | off | off | Fast run |
| any other setting | | | | Refused |

A cut wire reads as off, which is explore. A safe or fast run without saved maps is also refused. CAL alone is
decoded but shown as refused: the line sensor is calibrated with the [bench firmware](../../../tools/bench/README.md).
The switch is read only while the robot waits to start.

## Starting a run

```mermaid
stateDiagram-v2
    [*] --> Waiting
    Waiting --> Countdown: button pressed, mode can run
    Countdown --> Running: delay over
    Running --> Saving: map save due
    Saving --> Running: saved
    Running --> EndedOk: done
    Running --> EndedBad: fault
```

- The press counts only if the button was seen released since boot, so a stuck or shorted wire never starts the
  robot. A press on a refused setting is ignored: release and press again.
- The countdown (`PANEL_START_DELAY_MS`) gives time to take your hands away.
- A finished robot must be reset before its next trial.

## LEDs

| State | Green | Red |
|---|---|---|
| Waiting | 1 blink = explore, 2 = safe, 3 = fast | off (slow blink: no line calibration) |
| Waiting, setting refused | off | fast blink |
| Countdown | fast blink | off |
| Running | slow blink | off |
| **Saving: do not touch, do not switch off** | solid | solid |
| Ended normally | solid | off |
| Ended badly (fault, or a save failed) | solid | solid |
