// ============================================================================
// main.cpp  --  the control loop: readSensors() then runAlgorithm() every
// CONTROL_LOOP_PERIOD_MS. Hardware only through src/hal/ and src/app/; the run logic is
// include/mission/RunLoop.h.
// ============================================================================

#include <Arduino.h>

#include "app/eeprom_avr.h"
#include "app/heading_estimator.h"
#include "app/operator_io.h"
#include "core/RobotState.h"
#include "core/Scheduler.h"
#include "hal/encoders.h"
#include "hal/line_sensors.h"
#include "hal/motors.h"
#include "hal/ultrasonic.h"
#include "mission/RunLoop.h"
#include "panel/PanelLeds.h"
#include "panel/PanelStart.h"
#include "spec/tuning/Run.h"
#include "store/MapStore.h"

static RobotState g_state;
static RunLoop g_run;
static bool g_motorsEnabled = false;
static uint8_t g_dip = 0; // the DIP bank, read while the run waits for its start
static PanelStart g_start;

// Keeps the LEDs going while a save waits.
static void saveIdle(void *)
{
    PanelView view;
    view.run = PanelRun::Saving;
    operatorIoTick(millis(), view);
}

void setup()
{
    operatorIoInit();
    motorsInit(); // EN stays low (coast) until the control layer enables it
    encodersInit();
    lineSensorsInit();
    const bool imuPresent = headingEstimatorInit();
    ultrasonicInit();

    const LineCalibration cal = lineCalibrationFromSpec();
    runLoopInit(g_run, imuPresent, cal, PartRange{RUN_PART_FIRST, RUN_PART_LAST});

    // The maps kept from an earlier run.
    EepromPort eeprom = eepromAvrPort();
    eeprom.idle = saveIdle;
    runLoopSetStore(g_run, eeprom, storeCheck(eeprom));
}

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

static void runAlgorithm(const RobotState &state)
{
    // The DIP bank is read only while waiting to start.
    if (g_run.mission.stage == RunStage::WaitStart && !g_start.counting) {
        g_dip = operatorIoDip();
    }
    // A speed run takes the kept maps, and is refused without them.
    const PanelMode set = panelDecode(g_dip);
    runLoopSelect(g_run, set);
    const PanelMode mode = runLoopPanelMode(g_run, set);
    panelStartTick(g_start, state.timestampMs, operatorIoStartButton(), mode);

    float headingFixDeg = 0.0f;
    DriveCommand cmd = runLoopTick(g_run, state, g_start.go, headingFixDeg);
    const bool saving = runLoopSaveDue(g_run);
    if (saving) {
        cmd = DriveCommand{};
    }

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

    if (saving) {
        // The motors were cut with this tick's command: a duty left on would drive through the
        // wait. The next tick goes on from the robot at rest.
        runLoopSave(g_run);
    }

    PanelView view;
    view.run = runLoopPanelRun(g_run, g_start.counting);
    view.mode = mode;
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
