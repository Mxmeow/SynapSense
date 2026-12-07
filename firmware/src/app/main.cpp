// SynapSense detection firmware: generalized tonic-clonic seizure detection on the wrist.
//
//   IMU data-ready interrupt -> SynapIMU (calibrated samples, measured fs)
//     -> SynapRecorder (10 s window, snapshot per event)
//     -> SynapDetect (features every 1 s hop, MONITOR/CANDIDATE/ALARM/COOLDOWN)
//     -> SynapLED (local alert), SynapBLE (phone alert), SynapProto (serial/Teleplot)
//
// Contract: REQUIREMENTS.md. Checks: tests/check_serial.py, tests/check_ble.py, and the
// detector host tests (pio test -e native).
#include <Arduino.h>
#include <SynapBLE.h>
#include <SynapBattery.h>
#include <SynapDetect.h>
#include <SynapGauge.h>
#include <SynapIMU.h>
#include <SynapLED.h>
#include <SynapProto.h>
#include <SynapRecorder.h>

namespace {

constexpr const char* FW = "synapsense-0.1";
constexpr uint16_t ODR = 52;                       // nominal IMU rate; fs is measured (A3)
constexpr uint32_t STAT_PERIOD_MS = 5000;          // S5
constexpr uint32_t BLE_STATUS_PERIOD_MS = 10000;   // B6
constexpr uint32_t BATT_SAMPLE_PERIOD_MS = 1000;   // SynapGauge samples at 1 Hz
constexpr uint32_t ALARM_HOLD_AFTER_CLEAR_MS = 60000;  // L4
constexpr uint32_t TEST_FLASH_MS = 1000;
constexpr uint8_t STATE_FAULT = 4;
constexpr uint32_t IMU_STALL_MS = 1000;  // A1: no sample for this long while running = IMU fault
constexpr uint32_t IMU_RETRY_MS = 2000;  // A1: power-cycle and re-initialise a faulted IMU this often

synap::Detector detector;
synap::BatteryGauge gauge;
SynapRecorder recorder;

bool imuOk = false;
bool imuCalibrated = false;
uint32_t lastSampleMs = 0;
uint32_t lastImuRetry = 0;
uint16_t imuRetries = 0;
bool rawStream = true;
bool wasConnected = false;
uint16_t eventId = 0;  // last confirmed event; a pre-alert refers to eventId + 1
uint16_t testId = 0;
bool alarmLatched = false;
uint32_t alarmReleaseAt = 0;  // 0: hold until ACK
uint32_t testFlashUntil = 0;
uint32_t lastStat = 0;
uint32_t lastBleStatus = 0;
uint32_t lastBattSample = 0;
int lastVbatMv = -1;  // latest raw VBAT reading, for #STAT vbat= diagnostics
uint32_t dspMaxUs = 0;  // longest detector hop since the last #STAT (D8)

uint32_t upSeconds() { return millis() / 1000; }

uint8_t stateCode() { return imuOk ? (uint8_t)detector.state() : STATE_FAULT; }

void printInfo() {
  char fs[12];
  SynapProto::fmtFixed(fs, sizeof(fs), SynapIMU::measuredHz(), 2);
  SynapProto::tag("INFO",
                  "fw=%s fs=%s odr=%u win=%u hop=%u arange=%u grange=%u who=0x%02X gbias=%ld,%ld,%ld",
                  FW, fs, ODR, detector.windowSamples(), detector.hopSamples(), SynapIMU::ACCEL_RANGE_G,
                  SynapIMU::GYRO_RANGE_DPS, SynapIMU::whoAmI(), (long)SynapIMU::gyroBiasRaw(0),
                  (long)SynapIMU::gyroBiasRaw(1), (long)SynapIMU::gyroBiasRaw(2));
}

// Serial #TAG and BLE ALERT always go together (B5).
void alert(const char* tag, const char* type, uint16_t id, uint8_t conf, const char* extra) {
  if (extra != nullptr && extra[0] != '\0') {
    SynapProto::tag(tag, "id=%u conf=%u %s", id, conf, extra);
  } else {
    SynapProto::tag(tag, "id=%u conf=%u", id, conf);
  }
  SynapBLE::sendAlert(type, id, conf, upSeconds());
}

void updateLed() {
  using SynapLED::Mode;
  Mode m = Mode::Monitor;
  if (!imuOk) {
    m = Mode::Fault;
  } else if (alarmLatched || (testFlashUntil != 0 && (int32_t)(millis() - testFlashUntil) < 0)) {
    m = Mode::Alarm;
  } else if (detector.state() == synap::State::Candidate) {
    m = Mode::PreAlert;
  }
  SynapLED::setMode(m);
}

void handleCommand(const char* cmd, const char* src) {
  SynapProto::tag("CMD", "cmd=%s src=%s", cmd, src);
  if (strcmp(cmd, "INFO") == 0) {
    printInfo();
  } else if (strcmp(cmd, "TEST") == 0) {
    // S7 / B9: the whole alert path (snapshot, serial, BLE, LED) without a seizure.
    testId++;
    recorder.snapshot(testId);
    SynapProto::tag("TEST", "id=%u", testId);
    SynapBLE::sendAlert("TST", testId, 0, upSeconds());
    testFlashUntil = millis() + TEST_FLASH_MS;
  } else if (strcmp(cmd, "DUMP") == 0) {
    recorder.startDump();
  } else if (strcmp(cmd, "ACK") == 0) {
    alarmLatched = false;
    alarmReleaseAt = 0;
    SynapProto::tag("ACK", "id=%u", eventId);
  } else if (strcmp(cmd, "CANCEL") == 0) {
    if (detector.cancel()) {
      alert("CAN", "CAN", eventId + 1, 0, "reason=user");
    } else {
      SynapProto::tag("CMD", "ignored=CANCEL reason=no-pre-alert");
    }
  } else if (strcmp(cmd, "RAW") == 0) {
    rawStream = !rawStream;
    SynapProto::tag("RAW", "on=%u", rawStream);
  } else {
    SynapProto::tag("CMD", "unknown=%s", cmd);
  }
}

void handleSerialChar(int c) {
  switch (c) {
    case 'i': handleCommand("INFO", "usb"); break;
    case 't': handleCommand("TEST", "usb"); break;
    case 'd': handleCommand("DUMP", "usb"); break;
    case 'a': handleCommand("ACK", "usb"); break;
    case 'c': handleCommand("CANCEL", "usb"); break;
    case 'r': handleCommand("RAW", "usb"); break;
    case 'f':
      // Test hook for the IMU fault path (A1, L5): cut the IMU supply; the stall is detected and
      // the IMU re-initialised automatically. USB only: an open BLE link should not disable sensing.
      SynapProto::tag("CMD", "cmd=IMUOFF src=usb");
      SynapIMU::powerOff();
      break;
    default: SynapProto::tag("CMD", "unknown=%c", (char)c); break;
  }
}

void onTransition(synap::Transition tr) {
  using synap::Transition;
  char extra[32];
  uint8_t conf = detector.confidence();
  switch (tr) {
    case Transition::PreAlert:
      alert("PRE", "PRE", eventId + 1, conf, nullptr);
      break;
    case Transition::Confirmed:
      eventId++;
      recorder.snapshot(eventId);  // A9: the 10 s leading up to the confirmation
      snprintf(extra, sizeof(extra), "dur=%u", detector.evidence());
      alert("EVT", "EVT", eventId, conf, extra);
      alarmLatched = true;
      alarmReleaseAt = 0;
      break;
    case Transition::Cancelled:
      alert("CAN", "CAN", eventId + 1, conf, "reason=subsided");
      break;
    case Transition::Cleared:
      snprintf(extra, sizeof(extra), "dur=%u", detector.evidence());
      alert("CLR", "CLR", eventId, conf, extra);
      if (alarmLatched) alarmReleaseAt = millis() + ALARM_HOLD_AFTER_CLEAR_MS;
      break;
    case Transition::Resumed:
      // Same episode: no new #EVT (D5), but the phone and the LED must know it is back.
      alert("RES", "EVT", eventId, conf, nullptr);
      alarmLatched = true;
      alarmReleaseAt = 0;
      break;
    case Transition::Rearmed:
      SynapProto::tag("ARM", "after=%u", eventId);
      break;
    case Transition::None:
      break;
  }
}

void onSample(const SynapIMU::Sample& s) {
  recorder.push(s);
  float a[3], g[3];
  for (int i = 0; i < 3; i++) {
    a[i] = SynapIMU::accelG(s.a[i]);
    g[i] = SynapIMU::gyroDps(s.g[i], i);
  }

  if (rawStream) {
    SynapProto::TeleBatch b;
    b.add("ax", s.t_ms, a[0], 3);
    b.add("ay", s.t_ms, a[1], 3);
    b.add("az", s.t_ms, a[2], 3);
    b.add("gx", s.t_ms, g[0], 1);
    b.add("gy", s.t_ms, g[1], 1);
    b.add("gz", s.t_ms, g[2], 1);
    b.add("amag", s.t_ms, sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]), 3);
    b.add("gmag", s.t_ms, sqrtf(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]), 1);
    b.flush();
  }

  uint32_t t0 = micros();
  bool hop = detector.push(a[0], a[1], a[2], g[0], g[1], g[2]);
  if (!hop) return;
  uint32_t dt = micros() - t0;
  if (dt > dspMaxUs) dspMaxUs = dt;

  const synap::Features& f = detector.features();
  SynapProto::TeleBatch b;
  b.add("energy", s.t_ms, f.energy, 4);
  b.add("p2p", s.t_ms, f.p2p, 3);
  b.add("domf", s.t_ms, f.domf, 2);
  b.add("rhythm", s.t_ms, f.rhythm, 3);
  b.add("arms", s.t_ms, f.accelRms, 3);
  b.add("grms", s.t_ms, f.gyroRms, 1);
  b.add("jerk", s.t_ms, f.jerk, 1);
  b.add("score", s.t_ms, f.score, 0);
  b.add("state", s.t_ms, (float)stateCode(), 0);
  b.flush();

  if (detector.transition() != synap::Transition::None) onTransition(detector.transition());
}

// Slow housekeeping, called every loop pass. Two timing idioms used here:
//   - "(int32_t)(now - deadline) >= 0" asks "has the deadline passed?" and stays correct when
//     millis() wraps around to 0 after 49.7 days; "now >= deadline" would not.
//   - "last += PERIOD" instead of "last = now" keeps a steady 5 s / 10 s rhythm: a late pass
//     does not push every later report back.
void periodic() {
  uint32_t now = millis();
  if (alarmReleaseAt != 0 && (int32_t)(now - alarmReleaseAt) >= 0) {
    alarmLatched = false;
    alarmReleaseAt = 0;
  }
  if (testFlashUntil != 0 && (int32_t)(now - testFlashUntil) >= 0) testFlashUntil = 0;

  if (now - lastBattSample >= BATT_SAMPLE_PERIOD_MS) {
    lastBattSample += BATT_SAMPLE_PERIOD_MS;
    lastVbatMv = SynapBattery::milliVolts();
    gauge.add(lastVbatMv);
  }
  if (now - lastStat >= STAT_PERIOD_MS) {
    lastStat += STAT_PERIOD_MS;
    // stack_free: lowest free bytes ever seen on the 4 KB loop-task stack (FreeRTOS reports it
    // in 4-byte words, hence * 4). If it ever reached 0 the stack would overflow and crash.
    SynapProto::tag("STAT",
                    "up=%lu state=%u ble=%u sub=%u drop=%lu clip=%lu batt=%d vbat=%d led=%lu dsp_us=%lu stack_free=%lu",
                    upSeconds(), stateCode(), SynapBLE::connected(), SynapBLE::alertSubscribed(),
                    SynapIMU::dropCount(), SynapIMU::clipCount(), gauge.percent(), lastVbatMv,
                    (unsigned long)SynapLED::steps(),
                    (unsigned long)dspMaxUs, (unsigned long)(uxTaskGetStackHighWaterMark(nullptr) * 4));
    dspMaxUs = 0;
  }
  if (now - lastBleStatus >= BLE_STATUS_PERIOD_MS) {
    lastBleStatus += BLE_STATUS_PERIOD_MS;
    int pct = gauge.percent();
    if (pct >= 0) SynapBLE::setBattery(pct);
    SynapBLE::sendStatus(stateCode(), pct, upSeconds());
  }
}

}  // namespace

// Brings the IMU up. Calibration (2.5 s, wrist still) runs only the first time: after a
// mid-wear recovery the wrist may be moving, so the boot gyro bias and measured fs are kept.
bool startImu() {
  if (!SynapIMU::begin(ODR)) return false;
  if (!imuCalibrated) {
    SynapIMU::calibrate(ODR / 2, 2 * ODR);  // 0.5 s settle + 2 s still: gyro bias and real fs
    recorder.begin((uint16_t)lroundf(SynapIMU::measuredHz()));
    imuCalibrated = true;
  }
  detector.begin(SynapIMU::measuredHz());
  lastSampleMs = millis();
  return true;
}

// A1: at boot or mid-run. Detection stops, the LED shows the fault (L5), the phone gets FLT and
// STATUS reports state 4 until the IMU comes back.
void reportImuFault(const char* code) {
  imuOk = false;
  lastImuRetry = millis();
  SynapProto::tag("FAULT", "code=%s who=0x%02X", code, SynapIMU::whoAmI());
  SynapBLE::sendAlert("FLT", 0, 0, upSeconds());
}

void retryImu() {
  lastImuRetry = millis();
  imuRetries++;
  SynapIMU::powerOff();
  delay(50);
  if (startImu()) {
    imuOk = true;
    SynapProto::tag("IMU", "recovered retries=%u", imuRetries);
    printInfo();
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_PDM_PWR, OUTPUT);
  digitalWrite(PIN_PDM_PWR, LOW);  // E3: microphone unused
  SynapBattery::begin();
  SynapLED::begin();

  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 2000) delay(10);

  // BLE first, so the phone can still connect and see the fault if the IMU fails.
  SynapBLE::begin();

  imuOk = startImu();
  if (!imuOk) reportImuFault("IMU");
  printInfo();
  updateLed();
}

// One pass: note BLE link changes, handle commands from USB and the phone, then sleep until the
// IMU has a sample (at most 20 ms, so commands are never left waiting) and process it. The loop
// is event-driven: it runs about 54 times a second, once per sample, and the CPU sleeps in between.
void loop() {
  bool nowConnected = SynapBLE::connected();
  if (nowConnected != wasConnected) {
    wasConnected = nowConnected;
    SynapLED::setLinkUp(nowConnected);
    if (nowConnected) {
      SynapProto::tag("BLE", "conn");
    } else {
      SynapProto::tag("BLE", "disc reason=0x%02X", SynapBLE::lastDisconnectReason());
    }
  }

  int c;
  while ((c = SynapProto::readCommand()) >= 0) handleSerialChar(c);
  char cmd[SynapBLE::MAX_PAYLOAD + 1];
  while (SynapBLE::pollCommand(cmd, sizeof(cmd))) handleCommand(cmd, "ble");

  if (imuOk) {
    SynapIMU::Sample s;
    // Sleeps until the IMU data-ready interrupt (E1); the timeout keeps commands responsive.
    if (SynapIMU::waitSample(s, 20)) {
      lastSampleMs = millis();
      onSample(s);
    } else if (millis() - lastSampleMs > IMU_STALL_MS) {
      reportImuFault("IMU_STALL");
    }
    recorder.serviceDump(4);
  } else if (millis() - lastImuRetry >= IMU_RETRY_MS) {
    retryImu();
  } else {
    delay(20);
  }

  periodic();
  updateLed();
}
