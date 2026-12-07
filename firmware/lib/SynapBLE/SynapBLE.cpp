#include "SynapBLE.h"

#include <bluefruit.h>
#include <ctype.h>

namespace SynapBLE {
namespace {

// UUIDs are stored LSB first, as Bluefruit expects. Generated from the strings in the
// comments so the byte order cannot be mistyped; tests/check_ble.py uses the strings.
// D96E0001-3B84-4843-8030-0CFB9656EB19
const uint8_t UUID_SVC[16] = {0x19, 0xEB, 0x56, 0x96, 0xFB, 0x0C, 0x30, 0x80,
                              0x43, 0x48, 0x84, 0x3B, 0x01, 0x00, 0x6E, 0xD9};
// D96E0002-3B84-4843-8030-0CFB9656EB19
const uint8_t UUID_ALERT[16] = {0x19, 0xEB, 0x56, 0x96, 0xFB, 0x0C, 0x30, 0x80,
                                0x43, 0x48, 0x84, 0x3B, 0x02, 0x00, 0x6E, 0xD9};
// D96E0003-3B84-4843-8030-0CFB9656EB19
const uint8_t UUID_STATUS[16] = {0x19, 0xEB, 0x56, 0x96, 0xFB, 0x0C, 0x30, 0x80,
                                 0x43, 0x48, 0x84, 0x3B, 0x03, 0x00, 0x6E, 0xD9};
// D96E0004-3B84-4843-8030-0CFB9656EB19
const uint8_t UUID_CONTROL[16] = {0x19, 0xEB, 0x56, 0x96, 0xFB, 0x0C, 0x30, 0x80,
                                  0x43, 0x48, 0x84, 0x3B, 0x04, 0x00, 0x6E, 0xD9};

BLEService service(UUID_SVC);
BLECharacteristic alertChr(UUID_ALERT);
BLECharacteristic statusChr(UUID_STATUS);
BLECharacteristic controlChr(UUID_CONTROL);
BLEBas bas;
BLEDis dis;

QueueHandle_t cmdQueue = nullptr;
volatile bool isConnected = false;
volatile uint8_t discReason = 0;

struct Cmd {
  char text[MAX_PAYLOAD + 1];
};

void onConnect(uint16_t) { isConnected = true; }
void onDisconnect(uint16_t, uint8_t reason) {
  discReason = reason;
  isConnected = false;
}

// Runs in the Bluefruit callback task; normalise and hand off to the application loop.
// Bluefruit calls this from its own FreeRTOS task, which can run in the middle of the loop's
// work. Changing detector or LED state from here would race with the loop, so the command is
// copied into a queue (a thread-safe mailbox) and the loop acts on it in pollCommand().
void onControlWrite(uint16_t, BLECharacteristic*, uint8_t* data, uint16_t len) {
  Cmd c = {};
  size_t n = 0;
  for (uint16_t i = 0; i < len && n < MAX_PAYLOAD; i++) {
    char ch = (char)data[i];
    if (ch == '\r' || ch == '\n' || ch == '\0') continue;
    c.text[n++] = (char)toupper((unsigned char)ch);
  }
  while (n > 0 && c.text[n - 1] == ' ') c.text[--n] = '\0';
  if (n > 0) xQueueSend(cmdQueue, &c, 0);  // drop if the app is 4 commands behind
}

void setupChr(BLECharacteristic& chr, uint8_t props, const char* name) {
  chr.setProperties(props);
  // Every characteristic is readable: Bluefruit gives the user description (0x2901) the
  // characteristic's read permission, so a write-only CONTROL would hide its "Control" label.
  bool writable = props & (CHR_PROPS_WRITE | CHR_PROPS_WRITE_WO_RESP);
  chr.setPermission(SECMODE_OPEN, writable ? SECMODE_OPEN : SECMODE_NO_ACCESS);
  chr.setMaxLen(MAX_PAYLOAD);
  chr.setUserDescriptor(name);
  chr.begin();
}

}  // namespace

void begin() {
  cmdQueue = xQueueCreate(4, sizeof(Cmd));

  Bluefruit.autoConnLed(false);  // SynapLED owns the blue LED
  Bluefruit.begin();
  Bluefruit.setTxPower(4);
  Bluefruit.setName(DEVICE_NAME);
  Bluefruit.Periph.setConnectCallback(onConnect);
  Bluefruit.Periph.setDisconnectCallback(onDisconnect);

  dis.setManufacturer("NYU EE4144");
  dis.setModel("SynapSense");
  dis.begin();

  bas.begin();
  bas.write(100);

  service.begin();
  setupChr(alertChr, CHR_PROPS_READ | CHR_PROPS_NOTIFY, "Alert");
  alertChr.write("NONE,0,0,0");
  setupChr(statusChr, CHR_PROPS_READ | CHR_PROPS_NOTIFY, "Status");
  statusChr.write("ST,0,-,0");
  setupChr(controlChr, CHR_PROPS_READ | CHR_PROPS_WRITE | CHR_PROPS_WRITE_WO_RESP, "Control");
  controlChr.write("NONE");  // a read returns the last command written, as sent
  controlChr.setWriteCallback(onControlWrite);

  // Flags (3) + TX power (3) + 128-bit service UUID (18) = 24 of 31 bytes; the name goes
  // in the scan response.
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addService(service);
  Bluefruit.ScanResponse.addName();
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244);  // 20 ms fast, 152.5 ms slow (units of 0.625 ms)
  Bluefruit.Advertising.setFastTimeout(30);    // E4: drop to the slow interval after 30 s
  Bluefruit.Advertising.start(0);
}

bool connected() { return isConnected; }

uint8_t lastDisconnectReason() { return discReason; }

bool alertSubscribed() { return isConnected && alertChr.notifyEnabled(); }

// write() updates the value a phone gets when it reads the characteristic, so the last alert
// can still be read after reconnecting (B7). notify() pushes it to a phone that subscribed.
// The time is cut to 6 digits so the whole text always fits one 20-byte notification.
bool sendAlert(const char* type, uint16_t id, uint8_t conf, uint32_t t_s) {
  char buf[MAX_PAYLOAD + 1];
  snprintf(buf, sizeof(buf), "%s,%u,%u,%lu", type, id, conf, (unsigned long)(t_s % 1000000UL));
  alertChr.write(buf);
  return alertSubscribed() && alertChr.notify(buf);
}

bool sendStatus(uint8_t state, int battPct, uint32_t up_s) {
  char buf[MAX_PAYLOAD + 1];
  if (battPct < 0) {
    snprintf(buf, sizeof(buf), "ST,%u,-,%lu", state, (unsigned long)(up_s % 1000000UL));
  } else {
    snprintf(buf, sizeof(buf), "ST,%u,%d,%lu", state, battPct, (unsigned long)(up_s % 1000000UL));
  }
  statusChr.write(buf);
  return isConnected && statusChr.notifyEnabled() && statusChr.notify(buf);
}

void setBattery(uint8_t pct) {
  bas.write(pct);
  if (isConnected) bas.notify(pct);
}

bool pollCommand(char* out, size_t len) {
  Cmd c;
  if (cmdQueue == nullptr || xQueueReceive(cmdQueue, &c, 0) != pdTRUE) return false;
  strncpy(out, c.text, len - 1);
  out[len - 1] = '\0';
  return true;
}

}  // namespace SynapBLE
