// ============================================================================
//  store/RunTrace.h  --  a record of the last run, kept in the EEPROM so a run made with no cable
//  can be read afterwards. Pure logic, no Arduino.h - testable under env:native.
//
//  One sample every TRACE_EVERY_MM of odometer while the run goes (every TRACE_IDLE_MS while it
//  stands or turns on the spot): the odometer and the time it was reached at, phase, fault, moves,
//  speed, heading and the three ultrasonic readings. By distance, so two runs can be laid side by
//  side at the same place on the route and the time between two points read off.
//  The EEPROM starts a byte write and lets the CPU go on, so the
//  samples are written as the run drives, a byte a tick, never waiting on the chip (a map save
//  waits, and cannot be made on the move). A sample that finds the queue still full is dropped and
//  counted.
//
//    TRACE_ADDR   header: magic, format, run id        4 bytes
//                 samples, one after the other         TRACE_RECORD_BYTES each
//
//  A full region goes round again: the end of a run, where it went wrong, is always kept.
//  Each sample carries the run id, so the samples a longer earlier run left behind are not read as
//  this run's. The region lies past the maps' layout (store/MapStore.h) and touches nothing of it.
// ============================================================================

#pragma once

#include <stdint.h>

#include "spec/fixed/Hardware.h"
#include "store/EepromPort.h"
#include "store/MapStore.h"

constexpr uint16_t TRACE_ADDR = 1024;
constexpr uint16_t TRACE_MAGIC = 0x5452;   // "RT"
constexpr uint8_t TRACE_FORMAT = 3;        // 3: four bits of phase, and the region goes round
constexpr uint16_t TRACE_HEADER_BYTES = 4; // magic (2), format, run id
constexpr uint16_t TRACE_RECORD_BYTES = 13;
constexpr uint16_t TRACE_FIRST_ADDR = TRACE_ADDR + TRACE_HEADER_BYTES;
constexpr uint16_t TRACE_RECORDS_MAX = (EEPROM_BYTES - TRACE_FIRST_ADDR) / TRACE_RECORD_BYTES;
constexpr uint16_t TRACE_END_ADDR = TRACE_FIRST_ADDR + TRACE_RECORDS_MAX * TRACE_RECORD_BYTES;
// A sample every 90 mm: at 650 mm/s, the fast run's top level, 94 bytes a second of the 100 a
// byte-a-tick writer can start. Standing still: a sample every 300 ms.
constexpr uint16_t TRACE_EVERY_MM = 90;
constexpr uint16_t TRACE_IDLE_MS = 300;
static_assert(TRACE_ADDR >= STORE_END, "the trace must not overlap the map layout");
static_assert(TRACE_RECORD_BYTES * 650 / TRACE_EVERY_MM <= 100,
              "a byte a 10 ms tick must keep up with the samples at the top speed");

// A sample in natural units. Packed: time in 10 ms, speed in 8 mm/s, the readings in 4 mm.
struct TraceSample {
    uint32_t tMs = 0; // since the run began
    uint8_t phase = 0;
    uint8_t fault = 0;
    uint8_t moves = 0;
    uint16_t distMm = 0; // the odometer, from the run's start
    int16_t speedMmS = 0;
    int16_t headingDeg = 0;
    uint16_t usFrontMm = 0; // 0 = no echo
    uint16_t usLeftMm = 0;
    uint16_t usRightMm = 0;
};

namespace run_trace_detail
{

inline uint8_t clampU8(int32_t v)
{
    return static_cast<uint8_t>(v < 0 ? 0 : (v > 255 ? 255 : v));
}

inline void pack(const TraceSample &s, uint8_t runId, uint8_t out[TRACE_RECORD_BYTES])
{
    uint32_t t10 = s.tMs / 10u;
    t10 = t10 > 0xFFFEu ? 0xFFFEu : t10; // 0xFFFF is never a time: an unwritten cell reads FF
    out[0] = static_cast<uint8_t>(t10 & 0xFFu);
    out[1] = static_cast<uint8_t>(t10 >> 8);
    out[2] = static_cast<uint8_t>((s.phase & 15u) | ((s.fault & 15u) << 4));
    out[3] = s.moves;
    out[4] = runId;
    int32_t sp = s.speedMmS / 8;
    sp = sp < -128 ? -128 : (sp > 127 ? 127 : sp);
    out[5] = static_cast<uint8_t>(s.distMm & 0xFFu);
    out[6] = static_cast<uint8_t>(s.distMm >> 8);
    out[7] = static_cast<uint8_t>(static_cast<int8_t>(sp));
    out[8] = static_cast<uint8_t>(static_cast<uint16_t>(s.headingDeg) & 0xFFu);
    out[9] = static_cast<uint8_t>(static_cast<uint16_t>(s.headingDeg) >> 8);
    out[10] = clampU8(s.usFrontMm / 4);
    out[11] = clampU8(s.usLeftMm / 4);
    out[12] = clampU8(s.usRightMm / 4);
}

} // namespace run_trace_detail

// The writer: a small queue of bytes for sequential addresses, drained a byte a tick.
struct RunTrace {
    EepromPort port; // not plugged: nothing is kept
    static constexpr uint8_t kQueue = 32;
    uint8_t fifo[kQueue];
    uint8_t head = 0;
    uint8_t count = 0;
    uint16_t writeAddr = TRACE_ADDR; // where the byte at the queue's head goes
    uint16_t nextAddr = TRACE_ADDR;  // where the next byte put goes
    uint8_t runId = 0;
    bool began = false;
    uint16_t records = 0; // samples queued
    uint16_t dropped = 0; // samples that found no room
};

inline void runTraceInit(RunTrace &rt, const EepromPort &port)
{
    rt = RunTrace{};
    rt.port = port;
}

namespace run_trace_detail
{

// The address after `a`: from the region's end back to the first sample.
inline uint16_t after(uint16_t a)
{
    return a + 1u == TRACE_END_ADDR ? TRACE_FIRST_ADDR : static_cast<uint16_t>(a + 1u);
}

inline uint16_t timeAt(const EepromPort &p, uint16_t slot)
{
    const uint16_t a = static_cast<uint16_t>(TRACE_FIRST_ADDR + slot * TRACE_RECORD_BYTES);
    return static_cast<uint16_t>(p.read(p.ctx, a) | (p.read(p.ctx, a + 1) << 8));
}

inline bool put(RunTrace &rt, uint8_t b)
{
    if (rt.count >= RunTrace::kQueue) {
        return false;
    }
    rt.fifo[static_cast<uint8_t>((rt.head + rt.count) % RunTrace::kQueue)] = b;
    ++rt.count;
    rt.nextAddr = after(rt.nextAddr);
    return true;
}

// The id of the run before, if the header is a good one.
inline bool readHeader(const EepromPort &p, uint8_t &runId)
{
    const uint16_t magic =
        static_cast<uint16_t>(p.read(p.ctx, TRACE_ADDR) | (p.read(p.ctx, TRACE_ADDR + 1) << 8));
    if (magic != TRACE_MAGIC || p.read(p.ctx, TRACE_ADDR + 2) != TRACE_FORMAT) {
        return false;
    }
    runId = p.read(p.ctx, TRACE_ADDR + 3);
    return true;
}

} // namespace run_trace_detail

// The run begins: a new run id, which makes the samples of the run before unreadable at once.
inline void runTraceBegin(RunTrace &rt)
{
    if (!eepromPlugged(rt.port) || rt.began) {
        return;
    }
    uint8_t before = 0;
    const bool had = run_trace_detail::readHeader(rt.port, before);
    rt.runId = static_cast<uint8_t>(had ? before + 1 : 1);
    rt.began = true;
    rt.count = 0;
    rt.head = 0;
    rt.writeAddr = TRACE_ADDR;
    rt.nextAddr = TRACE_ADDR;
    run_trace_detail::put(rt, static_cast<uint8_t>(TRACE_MAGIC & 0xFFu));
    run_trace_detail::put(rt, static_cast<uint8_t>(TRACE_MAGIC >> 8));
    run_trace_detail::put(rt, TRACE_FORMAT);
    run_trace_detail::put(rt, rt.runId);
}

// Queue a sample. False if it was dropped (no room in the queue).
inline bool runTracePut(RunTrace &rt, const TraceSample &s)
{
    if (!rt.began) {
        return false;
    }
    if (static_cast<uint16_t>(RunTrace::kQueue - rt.count) < TRACE_RECORD_BYTES) {
        ++rt.dropped;
        return false;
    }
    uint8_t rec[TRACE_RECORD_BYTES];
    run_trace_detail::pack(s, rt.runId, rec);
    for (uint8_t i = 0; i < TRACE_RECORD_BYTES; ++i) {
        run_trace_detail::put(rt, rec[i]);
    }
    ++rt.records;
    return true;
}

// Once a tick: start the next byte's write if the chip is free. Never waits. A byte that already
// holds its value is passed over (a write wears the cell).
inline void runTraceDrain(RunTrace &rt)
{
    if (!eepromPlugged(rt.port)) {
        return;
    }
    while (rt.count > 0 && rt.port.ready(rt.port.ctx)) {
        const uint8_t b = rt.fifo[rt.head];
        const uint16_t addr = rt.writeAddr;
        rt.head = static_cast<uint8_t>((rt.head + 1) % RunTrace::kQueue);
        --rt.count;
        rt.writeAddr = run_trace_detail::after(addr);
        if (rt.port.read(rt.port.ctx, addr) != b) {
            rt.port.write(rt.port.ctx, addr, b);
            return; // one write a tick: it finishes in the background
        }
    }
}

// Bytes still waiting to be written.
inline uint8_t runTracePending(const RunTrace &rt)
{
    return rt.count;
}

// ---- Reading it back ---------------------------------------------------------------------------

// The run id and the samples of the last run that began: `n` of them, the oldest in slot `first`,
// read with runTraceGet().
inline bool runTraceRead(const EepromPort &p, uint8_t &runId, uint16_t &n, uint16_t &first)
{
    if (!eepromPlugged(p) || !run_trace_detail::readHeader(p, runId)) {
        return false;
    }
    n = 0;
    first = 0;
    uint16_t lastT = 0;
    while (n < TRACE_RECORDS_MAX) {
        const uint16_t a = static_cast<uint16_t>(TRACE_FIRST_ADDR + n * TRACE_RECORD_BYTES);
        const uint16_t t10 = run_trace_detail::timeAt(p, n);
        if (p.read(p.ctx, a + 4) != runId || t10 == 0xFFFFu) {
            break;
        }
        if (t10 < lastT) {
            first = n; // gone round: from here on are the older ones
        }
        lastT = t10;
        ++n;
    }
    // Not full, it has not gone round: a time that steps back is a sample left from an earlier
    // format's run of the same id, and the run ends before it.
    if (n < TRACE_RECORDS_MAX && first != 0) {
        n = first;
        first = 0;
    }
    return true;
}

// The `i`th sample from the oldest.
inline TraceSample runTraceGet(const EepromPort &p, uint16_t first, uint16_t i)
{
    const uint16_t slot = static_cast<uint16_t>((first + i) % TRACE_RECORDS_MAX);
    const uint16_t a = static_cast<uint16_t>(TRACE_FIRST_ADDR + slot * TRACE_RECORD_BYTES);
    uint8_t r[TRACE_RECORD_BYTES];
    for (uint8_t k = 0; k < TRACE_RECORD_BYTES; ++k) {
        r[k] = p.read(p.ctx, static_cast<uint16_t>(a + k));
    }
    TraceSample s;
    s.tMs = static_cast<uint32_t>(r[0] | (r[1] << 8)) * 10u;
    s.phase = r[2] & 15u;
    s.fault = static_cast<uint8_t>(r[2] >> 4);
    s.moves = r[3];
    s.distMm = static_cast<uint16_t>(r[5] | (r[6] << 8));
    s.speedMmS = static_cast<int16_t>(static_cast<int8_t>(r[7]) * 8);
    s.headingDeg = static_cast<int16_t>(static_cast<uint16_t>(r[8] | (r[9] << 8)));
    s.usFrontMm = static_cast<uint16_t>(r[10] * 4);
    s.usLeftMm = static_cast<uint16_t>(r[11] * 4);
    s.usRightMm = static_cast<uint16_t>(r[12] * 4);
    return s;
}
