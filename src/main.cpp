// ============================================================================
//  main.cpp  --  fixed-period control loop scheduler.
//  Ticks at CONTROL_LOOP_PERIOD_MS: readSensors() then runAlgorithm().
//  Hardware is reached only through src/hal/* drivers and the glue in src/app/ - see
//  RobotState.h. The algorithm is the Section A run (include/mission/RunLoop.h): after the gyro is
//  zeroed at power-up the robot explores from where it stands until the approach marker, or every
//  reachable tile without a line calibration. The maps are saved to EEPROM at the finish and after
//  the proof (RunSave.h), with the robot standing still.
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

    // The maps kept from an earlier run: the exploring run saves its own at the finish, the safe
    // and the fast run drive them (runLoopSelect).
    EepromPort eeprom = eepromAvrPort();
    eeprom.idle = saveIdle;
    const StoreStatus stored = storeCheck(eeprom);
    runLoopSetStore(g_run, eeprom, stored);
    Serial.print(F("store: map A "));
    Serial.print(stored.mapA ? F("kept") : F("none"));
    Serial.print(F(", map B "));
    Serial.println(stored.mapB >= 0 ? F("kept") : F("none"));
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

// Writes the maps that are due. The robot has just stopped on the finish or ended the proof, and
// its motors were cut with this tick's command (runAlgorithm): a duty left on the pins would keep
// driving through the wait.
static void saveMaps()
{
    telemetrySaveBegin();
    const uint32_t beganMs = millis();
    runLoopSave(g_run);
    telemetrySaveEnd(g_run, millis() - beganMs);
}

// The Section A run: perception, mission, then the motors.
static void runAlgorithm(const RobotState &state)
{
    // The operator's start: the DIP bank is read only while waiting for it.
    if (g_run.mission.stage == RunStage::WaitStart && !g_start.counting) {
        g_dip = operatorIoDip();
    }
    // The setting while waiting: a speed run takes the kept maps into the mission, and is refused
    // if there are none (run_loop.md).
    runLoopSelect(g_run, panelDecode(g_dip));
    const PanelMode mode = runLoopPanelMode(g_run, panelDecode(g_dip));
    panelStartTick(g_start, state.timestampMs, operatorIoStartButton(), mode);
    // Only an exploring run overwrites the stored maps; the safe run saves a map it corrected; the
    // fast run reads them (ADR 0038).
    runSaveArm(g_run.save, mode == PanelMode::Explore);
    runSaveWriteBack(g_run.save, mode == PanelMode::SpeedSafe);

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
