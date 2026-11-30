// ============================================================================
//  ultrasonic.cpp  --  3x HC-SR04, round-robin, PCINT echo edges timed on
//  Timer5. Timer1 and Timer4 belong to the motor PWM, so the echo clock runs
//  on a timer of its own. See docs/architecture/modules/ultrasonic.md.
// ============================================================================

#include "hal/ultrasonic.h"

#include <Arduino.h> // A10..A12 for the pin asserts
#include <avr/interrupt.h>
#include <avr/io.h>
#include <util/atomic.h>
#include <util/delay.h>

#include "spec/fixed/Hardware.h"
#include "spec/measurements/Robot.h"
#include "spec/pins/PinMap.h"
#include "sense/UltrasonicMath.h"

static_assert(US_SENSOR_COUNT == 3, "front, left, right");
static_assert(US_SLOT_MS % CONTROL_LOOP_PERIOD_MS == 0, "slot must be whole ticks");
static_assert(US_TIMER_PRESCALER == 8, "TCCR5B below hardcodes CS51");

// The register code below is hand-mapped to these pins.
static_assert(PIN_US_FRONT_TRIG == 31, "front trigger must be pin 31 (PC6)");
static_assert(PIN_US_LEFT_TRIG == 33, "left trigger must be pin 33 (PC4)");
static_assert(PIN_US_RIGHT_TRIG == 35, "right trigger must be pin 35 (PC2)");
static_assert(PIN_US_FRONT_ECHO == A10, "front echo must be A10 (PK2, PCINT18)");
static_assert(PIN_US_LEFT_ECHO == A12, "left echo must be A12 (PK4, PCINT20)");
static_assert(PIN_US_RIGHT_ECHO == A11, "right echo must be A11 (PK3, PCINT19)");

// Trigger pins 31/33/35 on PORTC.
static constexpr uint8_t kTrigBits[US_SENSOR_COUNT] = {_BV(PC6), _BV(PC4), _BV(PC2)};

// Echo pins A10/A12/A11 (front/left/right) on PORTK.
static constexpr uint8_t kEchoBits[US_SENSOR_COUNT] = {_BV(PK2), _BV(PK4), _BV(PK3)};

// Mounting offsets, same order as the Ultrasonic enum.
static constexpr int16_t kOffsetMm[US_SENSOR_COUNT] = {US_OFFSET_FRONT_MM, US_OFFSET_LEFT_MM,
                                                       US_OFFSET_RIGHT_MM};

static constexpr uint8_t kTrigMask = kTrigBits[0] | kTrigBits[1] | kTrigBits[2];
static constexpr uint8_t kEchoMask = kEchoBits[0] | kEchoBits[1] | kEchoBits[2];
static constexpr uint8_t kSlotTicks = US_SLOT_MS / CONTROL_LOOP_PERIOD_MS;

// Written by the ISR.
static volatile uint16_t g_startTicks = 0;
static volatile uint16_t g_endTicks = 0;
static volatile bool g_haveStart = false;
static volatile bool g_haveEnd = false;
static volatile uint8_t g_activeEcho = 0;

static uint8_t g_sensor = 0;
static uint8_t g_tickInSlot = 0;
static bool g_slotStored = false;

static uint16_t g_distanceMm[US_SENSOR_COUNT] = {0};
static uint8_t g_validMask = 0;

static void startPing(uint8_t s)
{
    g_slotStored = false;

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        g_activeEcho = kEchoBits[s];
        g_haveStart = false;
        g_haveEnd = false;
        TCNT5 = 0;
        PCMSK2 = g_activeEcho; // listen to this sensor only
        PCIFR = _BV(PCIF2);    // drop any edge already pending
    }

    // 10us trigger pulse. Read-modify-write: PC1 is the IR emitter.
    PORTC |= kTrigBits[s];
    _delay_us(10);
    PORTC = static_cast<uint8_t>(PORTC & ~kTrigBits[s]);
}

static void storeResult(uint8_t s, UltrasonicReading r)
{
    const uint8_t bit = static_cast<uint8_t>(1u << s);
    if (r.valid) {
        g_distanceMm[s] = r.distanceMm;
        g_validMask = static_cast<uint8_t>(g_validMask | bit);
    } else {
        g_distanceMm[s] = 0;
        g_validMask = static_cast<uint8_t>(g_validMask & ~bit);
    }
}

void ultrasonicInit()
{
    // Triggers are outputs, held low.
    DDRC |= kTrigMask;
    PORTC = static_cast<uint8_t>(PORTC & ~kTrigMask);

    // Echoes are inputs, pull-ups off.
    // PK0/PK1 (A8, A9) are left alone: they stay free for analog inputs.
    DDRK = static_cast<uint8_t>(DDRK & ~kEchoMask);
    PORTK = static_cast<uint8_t>(PORTK & ~kEchoMask);

    // Timer5 normal mode, prescaler 8.
    // 0.5us per tick, wraps at 32.7ms.
    TCCR5A = 0;
    TCCR5B = _BV(CS51);
    TIMSK5 = 0;

    PCMSK2 = 0;
    PCICR |= _BV(PCIE2);

    g_sensor = 0;
    g_tickInSlot = 0;
    startPing(g_sensor);
}

void ultrasonicUpdate()
{
    // Harvest as soon as the echo lands.
    if (!g_slotStored && g_haveEnd) {
        uint16_t start = 0;
        uint16_t end = 0;
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
        {
            start = g_startTicks;
            end = g_endTicks;
        }
        const uint16_t ticks = static_cast<uint16_t>(end - start);
        storeResult(g_sensor, ultrasonicReadingFromTicks(ticks, kOffsetMm[g_sensor]));
        g_slotStored = true;
    }

    if (++g_tickInSlot < kSlotTicks) {
        return;
    }
    g_tickInSlot = 0;

    // Silence is not an empty corridor. Report it as invalid.
    if (!g_slotStored) {
        storeResult(g_sensor, UltrasonicReading{});
    }

    g_sensor = static_cast<uint8_t>((g_sensor + 1) % US_SENSOR_COUNT);
    startPing(g_sensor);
}

uint16_t ultrasonicDistanceMm(Ultrasonic sensor)
{
    return g_distanceMm[static_cast<uint8_t>(sensor)];
}

uint8_t ultrasonicValidMask()
{
    return g_validMask;
}

// Shared by all of PORTK.
// PCMSK2 admits only the active sensor.
// Timer5's 16-bit temp register is per timer (datasheet p. 137-138), so the motor
// timers are unaffected. Any main-context TCNT5/OCR5x/ICR5 access needs ATOMIC_BLOCK.
ISR(PCINT2_vect)
{
    const uint16_t now = TCNT5;
    if (PINK & g_activeEcho) {
        g_startTicks = now;
        g_haveStart = true;
    } else if (g_haveStart) {
        g_endTicks = now;
        g_haveEnd = true;
        PCMSK2 = 0; // stop listening until the next ping
    }
}
