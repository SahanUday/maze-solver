// ============================================================================
//  spec/fixed/Hardware.h  --  clock, loop period, motor PWM and the chip and module settings.
// ============================================================================

#pragma once

#include <stdint.h>

// ---- Clock, loop and serial ------------------------------------ [DESIGN] --
constexpr uint32_t CPU_HZ = 16000000UL;
constexpr uint16_t CONTROL_LOOP_PERIOD_MS = 10; // 100 Hz, keeps PID dt fixed
constexpr uint32_t DEBUG_SERIAL_BAUD = 250000;  // exact divisor of 16 MHz

// ---- EEPROM ---------------------------------------------------- [DESIGN] --
// ATmega2560: 4 KB, one byte written in about 3.4 ms, 100,000 writes a byte.
constexpr uint16_t EEPROM_BYTES = 4096;

// ---- Motor PWM ------------------------------------------------- [DESIGN] --
// Fast PWM, ICRn as TOP, clk/1; 20 kHz is above audible. Duty is 0..MOTOR_PWM_TOP counts.
constexpr uint32_t MOTOR_PWM_FREQ_HZ = 20000;
static_assert(CPU_HZ % MOTOR_PWM_FREQ_HZ == 0, "PWM frequency must divide CPU_HZ exactly");
constexpr uint16_t MOTOR_PWM_TOP = CPU_HZ / MOTOR_PWM_FREQ_HZ - 1; // 799

// ---- IMU (MPU-6050) -------------------------------------------- [DESIGN] --
// Register values: docs/architecture/modules/imu.md.
constexpr uint8_t IMU_I2C_ADDRESS = 0x68;      // ADO left floating
constexpr uint32_t IMU_I2C_CLOCK_HZ = 400000;  // the MPU-6050's fast-mode limit
constexpr uint8_t IMU_STARTUP_DELAY_MS = 30;   // gyro start-up after clearing SLEEP
constexpr float GYRO_COUNTS_PER_DPS = 65.5f;   // +-500 deg/s full scale
constexpr uint16_t ACCEL_COUNTS_PER_G = 16384; // +-2 g full scale
// Wire has no timeout by default: a held bus would hang the loop with the motors driving.
constexpr uint32_t IMU_I2C_TIMEOUT_US = 3000;

// Gyro scale checked by hand-turned laps (2026-10-14): 1.001-1.002 of nominal.

// ---- IR array and ADC ------------------------------------------ [DESIGN] --
// Analog reflectance array read through the ADC. See docs/architecture/modules/line_sensors.md.
constexpr uint8_t IR_CHANNEL_COUNT = 8;

// ADC clock = CPU_HZ / IR_ADC_PRESCALER; the driver caps it at 1 MHz.
constexpr uint8_t IR_ADC_PRESCALER = 32;

// Wait after the emitter enable switches before a reading is valid.
constexpr uint16_t IR_EMITTER_SETTLE_US = 1000;

// 10-bit ADC.
constexpr uint16_t ADC_FULL_SCALE_COUNTS = 1023;
constexpr uint16_t ADC_NOISE_COUNTS = 1; // +-1 count, one sigma

// ---- Ultrasonic sensing ---------------------------------------- [DESIGN] --
// HC-SR04 x3, round-robin. See docs/architecture/modules/ultrasonic.md. Per-sensor offsets:
// measurements/Robot.h.
constexpr uint8_t US_SENSOR_COUNT = 3;

// One sensor per slot; 2 ticks, so slots land on tick boundaries.
constexpr uint8_t US_SLOT_MS = 20;

// Echo timer (Timer5) prescaler 8 at 16MHz gives 0.5us per tick.
constexpr uint8_t US_TIMER_PRESCALER = 8;

// Speed of sound at 20C. Temperature is not compensated.
constexpr uint16_t SPEED_OF_SOUND_M_S = 343;

// Stop listening before the module's own ~71 ms timeout; covers the 2250 mm longest sightline.
constexpr uint16_t US_RANGE_CAP_MM = 2500;

// US_RANGE_CAP_MM * 4000 / 343, in 0.5 us ticks.
constexpr uint16_t US_ECHO_TIMEOUT_TICKS =
    static_cast<uint16_t>((static_cast<uint32_t>(US_RANGE_CAP_MM) * 4000u) / SPEED_OF_SOUND_M_S);
