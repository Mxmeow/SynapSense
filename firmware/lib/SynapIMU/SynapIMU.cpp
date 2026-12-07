#include "SynapIMU.h"

#include <LSM6DS3.h>
#include <Wire.h>

namespace SynapIMU {
namespace {

// Register addresses and bits from the LSM6DS3TR-C datasheet (DocID030071).
constexpr uint8_t REG_DRDY_PULSE_CFG_G = 0x0B;  // bit7 DRDY_PULSED: 75 us pulses instead of a latched level
constexpr uint8_t REG_INT1_CTRL = 0x0D;         // bit0 INT1_DRDY_XL
constexpr uint8_t REG_CTRL3_C = 0x12;           // bit6 BDU, bit2 IF_INC
constexpr uint8_t REG_OUTX_L_G = 0x22;          // gyro X/Y/Z then accel X/Y/Z, 12 bytes
constexpr uint8_t WHO_AM_I_EXPECTED = 0x6A;

// I2C address 0x6A on the Sense; the library maps Wire to Wire1 for this board.
LSM6DS3 imu(I2C_MODE, 0x6A);

SemaphoreHandle_t drdySem = nullptr;
volatile uint32_t isrCount = 0;
uint32_t handledCount = 0;
uint32_t drops = 0;
uint32_t clips = 0;
uint16_t odr = 0;
uint8_t who = 0;
int32_t gyroBias[3] = {0, 0, 0};
float measured = 0;

// Interrupt service routine (ISR): runs the instant the IMU pulses INT1 ("new sample ready").
// An ISR must be very short, so it only counts the pulse and gives a semaphore (a "go" flag
// for FreeRTOS tasks). The loop task, asleep in waitSample(), wakes on it and does the slow
// I2C read. Between samples the CPU has nothing to do and sleeps (E1).
void onDataReady() {
  isrCount++;
  BaseType_t woken = pdFALSE;
  xSemaphoreGiveFromISR(drdySem, &woken);
  portYIELD_FROM_ISR(woken);
}

bool readRaw(Sample& s) {
  uint8_t buf[12];
  if (imu.readRegisterRegion(buf, REG_OUTX_L_G, sizeof(buf)) != IMU_SUCCESS) return false;
  // Each axis is a 16-bit signed (two's complement) number sent low byte first; join the two
  // bytes, then the int16_t cast restores the sign.
  for (int i = 0; i < 3; i++) {
    s.g[i] = (int16_t)(buf[2 * i] | (buf[2 * i + 1] << 8));
    s.a[i] = (int16_t)(buf[6 + 2 * i] | (buf[6 + 2 * i + 1] << 8));
  }
  return true;
}

}  // namespace

bool begin(uint16_t odr_hz) {
  odr = odr_hz;
  imu.settings.accelRange = ACCEL_RANGE_G;
  imu.settings.gyroRange = GYRO_RANGE_DPS;
  imu.settings.accelSampleRate = odr_hz;
  imu.settings.gyroSampleRate = odr_hz;
  imu.settings.accelFifoEnabled = 0;
  imu.settings.gyroFifoEnabled = 0;

  if (imu.begin() != IMU_SUCCESS) return false;
  Wire1.setClock(400000);  // fast-mode I2C: a 12-byte burst takes ~0.35 ms instead of ~1.3 ms
  imu.readRegister(&who, LSM6DS3_ACC_GYRO_WHO_AM_I_REG);
  if (who != WHO_AM_I_EXPECTED) return false;

  // Block data update so a read never mixes high and low bytes from two samples.
  imu.writeRegister(REG_CTRL3_C, 0x44);
  // Pulsed data-ready: a missed read cannot leave INT1 stuck high and stall acquisition.
  imu.writeRegister(REG_DRDY_PULSE_CFG_G, 0x80);
  imu.writeRegister(REG_INT1_CTRL, 0x01);

  if (drdySem == nullptr) drdySem = xSemaphoreCreateBinary();
  pinMode(PIN_LSM6DS3TR_C_INT1, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_LSM6DS3TR_C_INT1), onDataReady, RISING);

  // Discard whatever is in the output registers so the first pulse is seen.
  Sample dummy;
  readRaw(dummy);
  handledCount = isrCount;
  return true;
}

void powerOff() {
  pinMode(PIN_LSM6DS3TR_C_POWER, OUTPUT);
  digitalWrite(PIN_LSM6DS3TR_C_POWER, LOW);
}

bool waitSample(Sample& out, uint32_t timeout_ms) {
  if (drdySem == nullptr) return false;
  if (xSemaphoreTake(drdySem, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) return false;

  // The ISR counts every pulse; this counts every sample read. If more than one pulse arrived
  // since the last read, the IMU overwrote samples before we got to them: those are drops (A4).
  uint32_t seen = isrCount;
  if (seen - handledCount > 1) drops += seen - handledCount - 1;
  handledCount = seen;

  out.t_ms = millis();
  if (!readRaw(out)) return false;
  // A value at the top of the range means the sensor saturated ("clipped"): the real motion
  // was larger than it can measure (A7).
  for (int i = 0; i < 3; i++) {
    if (out.a[i] >= CLIP_LIMIT || out.a[i] <= -CLIP_LIMIT || out.g[i] >= CLIP_LIMIT ||
        out.g[i] <= -CLIP_LIMIT) {
      clips++;
      break;
    }
  }
  return true;
}

// Two measurements while the board is still:
//   - Gyro bias: a still gyroscope should read 0 dps but reads a small constant offset. The
//     average over n samples is that offset, and gyroDps() subtracts it from every reading.
//     The first `settle` samples are skipped because the gyro drifts while it warms up.
//   - Real sample rate: the IMU's own clock runs about 4% fast (54 Hz, not the nominal 52), and
//     frequencies computed with the wrong fs would be 4% off. Timing n samples with micros()
//     gives the true rate.
void calibrate(uint16_t settle, uint16_t n) {
  Sample s;
  for (uint16_t i = 0; i < settle && waitSample(s, 200); i++) {
  }
  int64_t sum[3] = {0, 0, 0};
  uint16_t got = 0;
  uint32_t firstUs = 0, lastUs = 0;
  while (got < n && waitSample(s, 200)) {
    lastUs = micros();
    if (got == 0) firstUs = lastUs;
    for (int i = 0; i < 3; i++) sum[i] += s.g[i];
    got++;
  }
  if (got < 2) return;
  for (int i = 0; i < 3; i++) gyroBias[i] = (int32_t)(sum[i] / got);
  measured = (got - 1) * 1e6f / (float)(lastUs - firstUs);
}

float gyroDps(int16_t raw, uint8_t axis) { return (raw - gyroBias[axis]) * GYRO_DPS_PER_LSB; }

uint16_t odrHz() { return odr; }
float measuredHz() { return measured > 0 ? measured : odr; }
int32_t gyroBiasRaw(uint8_t axis) { return gyroBias[axis]; }
uint8_t whoAmI() { return who; }
uint32_t dropCount() { return drops; }
uint32_t clipCount() { return clips; }

}  // namespace SynapIMU
