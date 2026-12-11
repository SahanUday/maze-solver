// ============================================================================
//  telemetry.cpp  --  see telemetry.h.
// ============================================================================

#include "app/telemetry.h"

#include <Arduino.h>

#include "spec/fixed/Hardware.h"
#include "spec/tuning/Run.h"

namespace
{

bool inSectionB(const MissionManager &m)
{
    return m.part == Part::BEntry || m.part == Part::BExplore || m.part == Part::BProve;
}

uint16_t exploreMoves(const MissionManager &m)
{
    return inSectionB(m) ? m.exploreB.moves : m.explore.moves;
}

uint16_t exploreTurns(const MissionManager &m)
{
    return inSectionB(m) ? m.exploreB.turns : m.explore.turns;
}

void printHex(const uint8_t *bytes, uint16_t count)
{
    for (uint16_t i = 0; i < count; ++i) {
        if (bytes[i] < 16) {
            Serial.print('0');
        }
        Serial.print(bytes[i], HEX);
    }
}

// A map as the robot holds it: "map A side S pos P heading H cells <hex> visited <hex>". A cell is
// one byte (low nibble the walls N E S W, high nibble the edges looked at), row by row from the
// map's north; cell i is visited if bit i % 8 of visited byte i / 8 is set.
template <uint8_t N> void printMap(char section, const maze::ExplorerT<N> &e)
{
    using E = maze::ExplorerT<N>;
    Serial.print(F("map "));
    Serial.print(section);
    Serial.print(F(" side "));
    Serial.print(E::kSide);
    Serial.print(F(" pos "));
    Serial.print(e.pos);
    Serial.print(F(" heading "));
    Serial.print(static_cast<uint8_t>(e.heading));
    Serial.print(F(" cells "));
    printHex(e.cell, E::kCells);
    Serial.print(F(" visited "));
    printHex(e.visited, sizeof e.visited);
    Serial.println();
}

// One status line. Columns are named by the `# status` header printed at the start:
//   t_ms phase fault moves turns flags(1 marker, 2 gap, 4 exiting, 8 entering B, 16 marker B
//   told) dist_mm speed_mm_s heading_deg us_front us_left us_right(mm, 0 = no echo) floor(0 black 1
//   white 2 air 3 mixed) line_err_mm ir0..ir7 duty_left duty_right looks proved white_mm edges
//   pitch_mm
// moves and turns are the explorer's of the part running: Section B's in its parts. looks and
// proved are Section B's proof (edges looked at; path length once proved, else 0). white_mm is how
// far the IR array has run over white without a break: Section B's finish is told at
// FINISH_WHITE_MIN_MM. edges is how many tile boundaries the step has taken from the side walls'
// ends, and pitch_mm the tile size it has learned from them (0: none yet).
void logStatus(const RunLoop &run, const RobotState &state, const DriveCommand &cmd)
{
    if (RUN_LOG_EVERY_MS == 0) {
        return;
    }
    static uint32_t lastMs = 0;
    static bool headerPrinted = false;
    const uint32_t nowMs = millis();
    if (!headerPrinted) {
        headerPrinted = true;
        Serial.println(F("# status t_ms,phase,fault,moves,turns,flags,dist,speed,heading,"
                         "usF,usL,usR,floor,lineErr,ir0..ir7,dutyL,dutyR,looks,proved,white,"
                         "edges,pitch"));
    }
    if (nowMs - lastMs < RUN_LOG_EVERY_MS) {
        return;
    }
    lastMs = nowMs;
    const MissionManager &m = run.mission;
    const Perception &p = run.perception;
    const uint8_t flags = static_cast<uint8_t>(
        (m.marker.atMarker ? 1 : 0) | (m.marker.gapSeen ? 2 : 0) | (m.marker.sideExit ? 4 : 0) |
        (m.entering ? 8 : 0) | (m.entry.markerSeen ? 16 : 0));
    Serial.print(nowMs);
    Serial.print(',');
    Serial.print(static_cast<uint8_t>(m.phase));
    Serial.print(',');
    Serial.print(static_cast<uint8_t>(m.fault));
    Serial.print(',');
    Serial.print(exploreMoves(m));
    Serial.print(',');
    Serial.print(exploreTurns(m));
    Serial.print(',');
    Serial.print(flags);
    Serial.print(',');
    Serial.print(static_cast<int>(p.motion.distMm));
    Serial.print(',');
    Serial.print(static_cast<int>(p.motion.speedMmS));
    Serial.print(',');
    Serial.print(static_cast<int>(p.motion.headingDeg));
    Serial.print(',');
    Serial.print((state.usValid & RobotState::kUsFront) != 0 ? state.distFrontMm : 0);
    Serial.print(',');
    Serial.print((state.usValid & RobotState::kUsLeft) != 0 ? state.distLeftMm : 0);
    Serial.print(',');
    Serial.print((state.usValid & RobotState::kUsRight) != 0 ? state.distRightMm : 0);
    Serial.print(',');
    Serial.print(static_cast<uint8_t>(p.floor));
    Serial.print(',');
    Serial.print(static_cast<int>(p.line.errMm));
    for (uint8_t ch = 0; ch < IR_CHANNEL_COUNT; ++ch) {
        Serial.print(',');
        Serial.print(state.irRaw[ch]);
    }
    Serial.print(',');
    Serial.print(cmd.left);
    Serial.print(',');
    Serial.print(cmd.right);
    Serial.print(',');
    Serial.print(m.sectionB.looks);
    Serial.print(',');
    Serial.print(m.sectionB.proved);
    Serial.print(',');
    Serial.print(static_cast<int>(p.whiteRunMm));
    const StepCell &step = inSectionB(m) ? m.exploreB.step : m.explore.step;
    Serial.print(',');
    Serial.print(step.boundaries);
    Serial.print(',');
    Serial.println(static_cast<int>(step.pitchEstMm));
}

void logPhaseChange(const RunLoop &run)
{
    static MissionPhase loggedPhase = MissionPhase::WaitStart;
    const MissionPhase phase = run.mission.phase;
    if (phase == loggedPhase) {
        return;
    }
    loggedPhase = phase;
    Serial.print(F("run: phase "));
    Serial.print(static_cast<uint8_t>(phase));
    Serial.print(F(" fault "));
    Serial.print(static_cast<uint8_t>(run.mission.fault));
    Serial.print(F(" moves "));
    Serial.print(exploreMoves(run.mission));
    Serial.print(F(" turns "));
    Serial.print(exploreTurns(run.mission));
    Serial.print(F(" part "));
    Serial.print(static_cast<uint8_t>(run.mission.part));
    Serial.print(F(" looks "));
    Serial.print(run.mission.sectionB.looks);
    Serial.print(F(" proved "));
    Serial.println(run.mission.sectionB.proved);
}

// Section A's map once the run has gone past its proof or stopped in Section A, if the run began
// there; Section B's once the run has stopped in it.
void logMaps(const RunLoop &run)
{
    static bool printedA = false;
    static bool printedB = false;
    const MissionManager &m = run.mission;
    const bool stopped = m.phase == MissionPhase::Done || m.phase == MissionPhase::Fault;
    const bool pastProof = static_cast<uint8_t>(m.part) > static_cast<uint8_t>(Part::AProve);
    if (!printedA && run.params.parts.first == Part::AExplore &&
        (pastProof || (stopped && !inSectionB(m)))) {
        printedA = true;
        printMap('A', m.explore.map);
    }
    if (!printedB && stopped && inSectionB(m)) {
        printedB = true;
        printMap('B', m.exploreB.map);
    }
}

} // namespace

void telemetrySaveBegin()
{
    Serial.println(F("store: saving the maps, the robot stands still"));
}

void telemetrySaveEnd(const RunLoop &run, uint32_t elapsedMs)
{
    Serial.print(runSaveFailed(run.save) ? F("store: save FAILED after ") : F("store: saved in "));
    Serial.print(elapsedMs);
    Serial.print(F(" ms, bytes written "));
    Serial.println(run.save.written);
}

void telemetryTick(const RunLoop &run, const RobotState &state, const DriveCommand &cmd)
{
    if (run.mission.start.started) {
        logStatus(run, state, cmd);
    }
    logPhaseChange(run);
    if (run.mission.start.started) {
        logMaps(run);
    }
}

void telemetryTrace(RunTrace &rt, const RunLoop &run, const RobotState &state)
{
    static_assert(static_cast<uint8_t>(MissionPhase::BackOut) < 16 &&
                      static_cast<uint8_t>(MissionFault::NoMarker) < 16,
                  "the trace keeps four bits of each");
    static bool finished = false;
    static bool firstDue = false;
    static uint32_t startMs = 0;
    static uint32_t lastMs = 0;
    static int32_t lastDistMm = 0;
    static int32_t startDistMm = 0;
    const MissionManager &m = run.mission;
    const bool going = m.stage == RunStage::Running;
    const bool ended = m.stage == RunStage::Done || m.stage == RunStage::Fault;
    if (!rt.began) {
        if (going) {
            startMs = state.timestampMs;
            lastMs = startMs;
            lastDistMm = static_cast<int32_t>(run.perception.motion.distMm);
            startDistMm = lastDistMm;
            runTraceBegin(rt);
            firstDue = true; // the first sample is at once
        }
    } else if (!finished && (going || ended)) {
        const Perception &p = run.perception;
        const int32_t distMm = static_cast<int32_t>(p.motion.distMm);
        const int32_t moved = distMm > lastDistMm ? distMm - lastDistMm : lastDistMm - distMm;
        if (!firstDue && !ended && moved < TRACE_EVERY_MM &&
            state.timestampMs - lastMs < TRACE_IDLE_MS) {
            runTraceDrain(rt);
            return;
        }
        firstDue = false;
        TraceSample s;
        s.tMs = state.timestampMs - startMs;
        s.phase = static_cast<uint8_t>(m.phase);
        s.fault = static_cast<uint8_t>(m.fault);
        const uint16_t moves = exploreMoves(m);
        s.moves = moves > 255 ? 255 : static_cast<uint8_t>(moves);
        const int32_t sinceStart = distMm - startDistMm;
        s.distMm =
            sinceStart < 0 ? 0 : (sinceStart > 65535 ? 65535 : static_cast<uint16_t>(sinceStart));
        s.speedMmS = static_cast<int16_t>(p.motion.speedMmS);
        s.headingDeg = static_cast<int16_t>(p.motion.headingDeg);
        s.usFrontMm = (state.usValid & RobotState::kUsFront) != 0 ? state.distFrontMm : 0;
        s.usLeftMm = (state.usValid & RobotState::kUsLeft) != 0 ? state.distLeftMm : 0;
        s.usRightMm = (state.usValid & RobotState::kUsRight) != 0 ? state.distRightMm : 0;
        if (runTracePut(rt, s)) {
            lastMs = state.timestampMs;
            lastDistMm = distMm;
            finished = ended; // the sample at the end is the last
        }
    }
    runTraceDrain(rt);
}

void telemetryTraceDump(const EepromPort &port)
{
    uint8_t id = 0;
    uint16_t n = 0;
    uint16_t first = 0;
    if (!runTraceRead(port, id, n, first)) {
        Serial.println(F("trace: none"));
        return;
    }
    Serial.print(F("trace: run "));
    Serial.print(id);
    Serial.print(F(" samples "));
    Serial.println(n);
    Serial.println(F("# trace t_ms,dist_mm,phase,fault,moves,speed,heading,usF,usL,usR"));
    for (uint16_t i = 0; i < n; ++i) {
        const TraceSample s = runTraceGet(port, first, i);
        Serial.print(F("trace,"));
        Serial.print(s.tMs);
        Serial.print(',');
        Serial.print(s.distMm);
        Serial.print(',');
        Serial.print(s.phase);
        Serial.print(',');
        Serial.print(s.fault);
        Serial.print(',');
        Serial.print(s.moves);
        Serial.print(',');
        Serial.print(s.speedMmS);
        Serial.print(',');
        Serial.print(s.headingDeg);
        Serial.print(',');
        Serial.print(s.usFrontMm);
        Serial.print(',');
        Serial.print(s.usLeftMm);
        Serial.print(',');
        Serial.println(s.usRightMm);
    }
}
