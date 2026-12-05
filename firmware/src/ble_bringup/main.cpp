// BLE bring-up: implements the full phone-facing BLE contract (REQUIREMENTS.md section B)
// with a TEST-triggered alert, so the BLE link can be verified before detection exists.
// Verify with: tests/check_ble.py   and the nRF Connect checklist (B12).
#include <Arduino.h>
#include <SynapBLE.h>
#include <SynapBattery.h>
#include <SynapGauge.h>
#include <SynapLED.h>
#include <SynapProto.h>

namespace {

constexpr const char* FW = "ble-bringup-0.1";
constexpr uint32_t STAT_PERIOD_MS = 5000;     // S5
constexpr uint32_t BLE_STATUS_PERIOD_MS = 10000;  // B6
constexpr uint32_t BATT_SAMPLE_PERIOD_MS = 1000;  // SynapGauge samples at 1 Hz
constexpr uint32_t TEST_ALARM_MS = 1000;

uint16_t alertId = 0;
uint32_t lastStat = 0;
uint32_t lastBattSample = 0;
int lastVbatMv = -1;
synap::BatteryGauge gauge;
uint32_t lastBleStatus = 0;
uint32_t testAlarmUntil = 0;
bool wasConnected = false;

void printInfo() { SynapProto::tag("INFO", "fw=%s fs=0 win=0 hop=0 arange=0 grange=0", FW); }

uint32_t upSeconds() { return millis() / 1000; }

void handleCommand(const char* cmd, const char* src) {
  SynapProto::tag("CMD", "cmd=%s src=%s", cmd, src);
  if (strcmp(cmd, "TEST") == 0) {
    alertId++;
    SynapProto::tag("TEST", "id=%u", alertId);
    bool sent = SynapBLE::sendAlert("TST", alertId, 0, upSeconds());
    SynapProto::tag("TX", "type=TST id=%u notified=%u", alertId, sent);
    SynapLED::setMode(SynapLED::Mode::Alarm);
    testAlarmUntil = millis() + TEST_ALARM_MS;
  } else if (strcmp(cmd, "ACK") == 0) {
    SynapProto::tag("ACK", "id=%u", alertId);
    SynapLED::setMode(SynapLED::Mode::Monitor);
  } else if (strcmp(cmd, "CANCEL") == 0) {
    SynapProto::tag("CAN", "id=%u", alertId);
    SynapBLE::sendAlert("CAN", alertId, 0, upSeconds());
  } else if (strcmp(cmd, "INFO") == 0) {
    printInfo();
  } else {
    SynapProto::tag("CMD", "unknown=%s", cmd);
  }
}

void handleSerialChar(int c) {
  switch (c) {
    case 'i': handleCommand("INFO", "usb"); break;
    case 't': handleCommand("TEST", "usb"); break;
    case 'a': handleCommand("ACK", "usb"); break;
    case 'c': handleCommand("CANCEL", "usb"); break;
    default: SynapProto::tag("CMD", "unknown=%c", (char)c); break;
  }
}

}  // namespace

void setup() {
  Serial.begin(115200);
  pinMode(PIN_PDM_PWR, OUTPUT);
  digitalWrite(PIN_PDM_PWR, LOW);  // E3: microphone unused
  SynapBattery::begin();

  SynapLED::begin();
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 2000) delay(10);

  SynapBLE::begin();
  printInfo();
  SynapProto::tag("BLE", "adv name=%s", SynapBLE::DEVICE_NAME);
}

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

  if (testAlarmUntil != 0 && (int32_t)(millis() - testAlarmUntil) >= 0) {
    testAlarmUntil = 0;
    if (SynapLED::mode() == SynapLED::Mode::Alarm) SynapLED::setMode(SynapLED::Mode::Monitor);
  }

  uint32_t now = millis();
  if (now - lastBattSample >= BATT_SAMPLE_PERIOD_MS) {
    lastBattSample += BATT_SAMPLE_PERIOD_MS;
    lastVbatMv = SynapBattery::milliVolts();
    gauge.add(lastVbatMv);
  }
  if (now - lastStat >= STAT_PERIOD_MS) {
    lastStat += STAT_PERIOD_MS;
    SynapProto::tag("STAT", "up=%lu state=0 ble=%u sub=%u drop=0 clip=0 batt=%d vbat=%d led=%lu",
                    upSeconds(), SynapBLE::connected(), SynapBLE::alertSubscribed(),
                    gauge.percent(), lastVbatMv, (unsigned long)SynapLED::steps());
  }
  if (now - lastBleStatus >= BLE_STATUS_PERIOD_MS) {
    lastBleStatus += BLE_STATUS_PERIOD_MS;
    int pct = gauge.percent();
    if (pct >= 0) SynapBLE::setBattery(pct);
    SynapBLE::sendStatus(0, pct, upSeconds());
  }

  delay(10);  // vTaskDelay: the CPU sleeps; BLE runs in the SoftDevice and its own task
}
