// IMU bring-up: proves acquisition, the data window and the serial/Teleplot contract on
// real hardware before any detection code exists.
// Verify with: tests/check_serial.py contract --stage imu   and   tests/check_serial.py dump
#include <Arduino.h>
#include <SynapIMU.h>
#include <SynapLED.h>
#include <SynapProto.h>
#include <SynapRecorder.h>

namespace {

constexpr const char* FW = "imu-bringup-0.2";
constexpr uint16_t ODR = 52;  // nominal LSM6DS3 ODR; #INFO declares the measured rate (A3)
constexpr uint32_t STAT_PERIOD_MS = 5000;

SynapRecorder recorder;
bool imuOk = false;
bool rawStream = true;
uint16_t testId = 0;
uint32_t lastStat = 0;

void printInfo() {
  char fs[12];
  SynapProto::fmtFixed(fs, sizeof(fs), SynapIMU::measuredHz(), 2);
  SynapProto::tag("INFO", "fw=%s fs=%s odr=%u win=0 hop=0 arange=%u grange=%u who=0x%02X gbias=%ld,%ld,%ld",
                  FW, fs, ODR, SynapIMU::ACCEL_RANGE_G, SynapIMU::GYRO_RANGE_DPS, SynapIMU::whoAmI(),
                  (long)SynapIMU::gyroBiasRaw(0), (long)SynapIMU::gyroBiasRaw(1), (long)SynapIMU::gyroBiasRaw(2));
}

void printStat() {
  SynapProto::tag("STAT", "up=%lu state=%u ble=0 sub=0 drop=%lu clip=%lu batt=-1 led=%lu",
                  millis() / 1000, imuOk ? 0 : 4, SynapIMU::dropCount(), SynapIMU::clipCount(),
                  (unsigned long)SynapLED::steps());
}

void handleCommand(int c) {
  switch (c) {
    case 'i': printInfo(); break;
    case 't':
      testId++;
      recorder.snapshot(testId);
      SynapProto::tag("TEST", "id=%u", testId);
      break;
    case 'd': recorder.startDump(); break;
    case 'r':
      rawStream = !rawStream;
      SynapProto::tag("RAW", "on=%u", rawStream);
      break;
    default: SynapProto::tag("CMD", "unknown=%c", (char)c); break;
  }
}

void emitTelemetry(const SynapIMU::Sample& s) {
  float a[3], g[3];
  for (int i = 0; i < 3; i++) {
    a[i] = SynapIMU::accelG(s.a[i]);
    g[i] = SynapIMU::gyroDps(s.g[i], i);
  }
  float amag = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
  float gmag = sqrtf(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]);

  SynapProto::TeleBatch b;
  b.add("ax", s.t_ms, a[0], 3);
  b.add("ay", s.t_ms, a[1], 3);
  b.add("az", s.t_ms, a[2], 3);
  b.add("gx", s.t_ms, g[0], 1);
  b.add("gy", s.t_ms, g[1], 1);
  b.add("gz", s.t_ms, g[2], 1);
  b.add("amag", s.t_ms, amag, 3);
  b.add("gmag", s.t_ms, gmag, 1);
  b.flush();
}

}  // namespace

void setup() {
  Serial.begin(115200);
  pinMode(PIN_PDM_PWR, OUTPUT);
  digitalWrite(PIN_PDM_PWR, LOW);  // E3: microphone unused, keep it unpowered

  SynapLED::begin();

  // Give a USB host up to 2 s to open the port so the boot lines are not lost.
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 2000) delay(10);

  imuOk = SynapIMU::begin(ODR);
  if (imuOk) {
    SynapIMU::calibrate(ODR / 2, 2 * ODR);  // 0.5 s settle + 2 s average; keep the board still
    recorder.begin((uint16_t)lroundf(SynapIMU::measuredHz()));
  } else {
    SynapProto::tag("FAULT", "code=IMU who=0x%02X", SynapIMU::whoAmI());
    SynapLED::setMode(SynapLED::Mode::Fault);
  }
  printInfo();
}

void loop() {
  int c;
  while ((c = SynapProto::readCommand()) >= 0) handleCommand(c);

  if (imuOk) {
    SynapIMU::Sample s;
    if (SynapIMU::waitSample(s, 100)) {  // sleeps until the IMU data-ready interrupt
      recorder.push(s);
      if (rawStream) emitTelemetry(s);
    }
    recorder.serviceDump(4);
  } else {
    delay(100);
  }

  if (millis() - lastStat >= STAT_PERIOD_MS) {
    lastStat += STAT_PERIOD_MS;
    printStat();
  }
}
