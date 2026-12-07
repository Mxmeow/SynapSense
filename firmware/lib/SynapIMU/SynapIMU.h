// SynapIMU - interrupt-driven LSM6DS3TR-C acquisition for the XIAO nRF52840 Sense.
//
// The IMU free-runs at its own output data rate and pulses INT1 (P0.11) on every new
// accelerometer sample. The ISR only gives a semaphore, so the calling task sleeps
// between samples instead of polling (REQUIREMENTS.md A2, E1).
#pragma once
#include <Arduino.h>

namespace SynapIMU {

// Full-scale ranges. +/-16 g and +/-2000 dps keep vigorous shaking from clipping (A7).
constexpr uint16_t ACCEL_RANGE_G = 16;
constexpr uint16_t GYRO_RANGE_DPS = 2000;

// LSB sizes from the LSM6DS3TR-C datasheet, table 3.
constexpr float ACCEL_G_PER_LSB = 0.000488f;  // 0.488 mg/LSB at +/-16 g
constexpr float GYRO_DPS_PER_LSB = 0.070f;    // 70 mdps/LSB at +/-2000 dps

constexpr int16_t CLIP_LIMIT = 32700;          // |raw| at or above this counts as clipped

struct Sample {
  uint32_t t_ms;   // device time when the sample was read
  int16_t a[3];    // raw accel x, y, z
  int16_t g[3];    // raw gyro x, y, z
};

// Powers the IMU, checks WHO_AM_I, configures ranges, ODR and the data-ready interrupt.
// odr_hz must be one of 13, 26, 52, 104, 208. Returns false on any failure (A1).
bool begin(uint16_t odr_hz);
// Cuts the IMU supply (pin 15 = P1.08). begin() powers it again, so powerOff(), a short wait
// and begin() reset a stuck IMU in hardware.
void powerOff();

// Blocks until the next sample or timeout. Returns false on timeout or bus error.
bool waitSample(Sample& out, uint32_t timeout_ms);

// Run once at boot with the board still. Discards `settle` samples (gyro turn-on and filter
// settling), then averages n samples to get the gyro zero-rate offset and times them with
// micros() to measure the real output data rate. The LSM6DS3TR-C's internal oscillator can be
// several percent off nominal, so signal processing must use measuredHz(), not odrHz().
void calibrate(uint16_t settle, uint16_t n);

uint16_t odrHz();        // nominal ODR requested from the IMU
float measuredHz();      // ODR measured by calibrate(); falls back to nominal
int32_t gyroBiasRaw(uint8_t axis);
uint8_t whoAmI();
uint32_t dropCount();   // data-ready pulses that arrived before the previous one was handled
uint32_t clipCount();   // samples with any axis at full scale

inline float accelG(int16_t raw) { return raw * ACCEL_G_PER_LSB; }
float gyroDps(int16_t raw, uint8_t axis);  // bias-corrected

}  // namespace SynapIMU
