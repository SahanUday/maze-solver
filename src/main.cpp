// ============================================================================
//  main.cpp  --  fixed-period control loop scheduler.
//  Ticks at CONTROL_LOOP_PERIOD_MS: readSensors() then runAlgorithm().
//  Hardware is reached only through src/hal/* drivers and the glue in src/app/ - see
//  RobotState.h. The algorithm is the course run (include/mission/RunLoop.h), set by the panel:
//  explore, which goes as far as the line calibration and the course let it, or a safe or fast run
//  on the maps it kept. The maps are saved to EEPROM as the run makes them due (RunSave.h), with
//  the robot standing still.
// ============================================================================

#include <Arduino.h>

#include "app/eeprom_avr.h"
#include "app/heading_estimator.h"
#include "app/operator_io.h"
#include "app/telemetry.h"
#include "core/RobotState.h"
#include "core/Scheduler.h"
#include "hal/encoders.h"
#include "hal/line_sensors.h"
#include "hal/motors.h"
#include "hal/ultrasonic.h"
#include "line_cal_store.h"
#include "mission/RunLoop.h"
#include "panel/PanelLeds.h"
#include "panel/PanelStart.h"
#include "spec/fixed/Hardware.h"
#include "spec/pins/Wired.h"
#include "spec/tuning/Run.h"
#include "store/MapStore.h"

static RobotState g_state;
static RunLoop g_run;
static bool g_motorsEnabled = false;
static bool g_haveCal = false; // a usable IR line calibration was loaded at boot
static uint8_t g_dip = 0;      // the DIP bank, read while the run waits for its start
static PanelStart g_start(BUTTON_WIRED);
static RunTrace g_trace; // the record of the run, kept in the EEPROM

// A save waits for the chip with the control loop stopped; this keeps the LEDs showing it.
static void saveIdle(void *)
{
    PanelView view;
    view.run = PanelRun::Saving;
    operatorIoTick(millis(), view);
}

void setup()
{
    Serial.begin(DEBUG_SERIAL_BAUD);
    operatorIoInit();
    motorsInit(); // EN stays low (coast) until the control layer enables it
    encodersInit();
    lineSensorsInit();
    const bool imuPresent = headingEstimatorInit();
    ultrasonicInit();

    // The IR calibration is kept in EEPROM (line_cal_store.h). Without one that looks real the run
    // reads walls only: it explores every reachable tile and stops, and cannot see the marker.
    LineCalibration cal;
    bool migrated = false;
    g_haveCal = lineCalLoad(cal, &migrated) && lineCalibrationLooksReal(cal);
    if (migrated) {
        Serial.println(F("store: line calibration moved into the layout"));
    }
    runLoopInit(g_run, imuPresent, g_haveCal ? &cal : nullptr,
                PartRange{RUN_PART_FIRST, RUN_PART_LAST});

    // The maps kept from an earlier run: the exploring run saves its own, the safe and the fast run
    // drive them (runLoopSelect).
    EepromPort eeprom = eepromAvrPort();
    eeprom.idle = saveIdle;
    const StoreStatus stored = storeCheck(eeprom);
    runLoopSetStore(g_run, eeprom, stored);
    runTraceInit(g_trace, eepromAvrPort());
    telemetryTraceDump(g_trace.port);
    Serial.print(F("store: map A "));
    Serial.print(stored.mapA ? F("kept") : F("none"));
    Serial.print(F(", map B "));
    Serial.print(stored.mapB >= 0 ? F("kept") : F("none"));
    Serial.print(F(", line "));
    Serial.println(stored.line ? F("kept") : F("none"));
    LineProfile line;
    if (storeReadLine(eeprom, line)) { // the line's heading every LINE_PROFILE_STEP_MM, 2 deg steps
        Serial.print(F("line:"));
        for (uint8_t i = 0; i < line.count; ++i) {
            Serial.print(' ');
            Serial.print(line.heading[i]);
        }
        Serial.println();
    }
    if (!imuPresent) {
        Serial.println(F("run: no gyro, will not start"));
    } else {
        Serial.println(g_haveCal ? F("run: line calibration loaded")
                                 : F("run: walls only (no line calibration)"));
    }
    Serial.println(F("maze-solver: fixed-period loop starting"));
}

// Drivers populate g_state from hardware.
static void readSensors(RobotState &state)
{
    encodersRead(state.encoderCountL, state.encoderCountR);
    lineSensorsRead(state.irRaw);
    headingEstimatorRead(state);
    ultrasonicUpdate();
    state.distFrontMm = ultrasonicDistanceMm(Ultrasonic::Front);
    state.distLeftMm = ultrasonicDistanceMm(Ultrasonic::Left);
    state.distRightMm = ultrasonicDistanceMm(Ultrasonic::Right);
    state.usValid = ultrasonicValidMask();
}

// Writes the maps that are due. The robot stands still, and its motors were cut with this tick's
// command (runAlgorithm): a duty left on the pins would keep driving through the wait.
static void saveMaps()
{
    telemetrySaveBegin();
    const uint32_t beganMs = millis();
    runLoopSave(g_run);
    telemetrySaveEnd(g_run, millis() - beganMs);
}

// The run: perception, mission, then the motors.
static void runAlgorithm(const RobotState &state)
{
    // The operator's start: the DIP bank is read only while waiting for it.
    if (g_run.mission.stage == RunStage::WaitStart && !g_start.counting) {
        g_dip = operatorIoDip();
    }
    // The setting while waiting: a speed run takes the kept maps into the mission, and is refused
    // if there are none (run_loop.md).
    const PanelMode set = panelDecode(g_dip);
    runLoopSelect(g_run, set);
    const PanelMode mode = runLoopPanelMode(g_run, set);
    panelStartTick(g_start, state.timestampMs, operatorIoStartButton(), mode);

    float headingFixDeg = 0.0f;
    DriveCommand cmd = runLoopTick(g_run, state, g_start.go, headingFixDeg);
    // A save that is due waits for the chip: the robot stands still, motors off, for it.
    const bool saving = runLoopSaveDue(g_run);
    if (saving) {
        cmd = DriveCommand{};
    }

    // The corridor's measured direction, handed back to the gyro (StepCell.h).
    if (headingFixDeg != 0.0f) {
        headingEstimatorApplyFix(headingFixDeg);
    }

    if (cmd.enable != g_motorsEnabled) {
        motorsEnable(cmd.enable);
        g_motorsEnabled = cmd.enable;
    }
    if (cmd.enable) {
        motorSet(Motor::Left, cmd.left);
        motorSet(Motor::Right, cmd.right);
    }

    telemetryTick(g_run, state, cmd);
    telemetryTrace(g_trace, g_run, state);
    if (saving) {
        saveMaps(); // the next tick goes on from the robot at rest
    }

    PanelView view;
    view.run = runLoopPanelRun(g_run, g_start.counting);
    view.mode = mode;
    view.noCalibration = !g_haveCal;
    operatorIoTick(state.timestampMs, view);
}

void loop()
{
    static uint32_t nextTickMs = 0;
    const uint32_t nowMs = millis();

    if (!tickDue(nowMs, nextTickMs, CONTROL_LOOP_PERIOD_MS)) {
        return;
    }

    g_state.timestampMs = nowMs;
    readSensors(g_state);
    runAlgorithm(g_state);
}
