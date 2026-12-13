// SynapBLE - the phone link: advertising, the SynapSense service (ALERT, STATUS, CONTROL), Battery and Device Info.
//
// Custom service D96E0001-3B84-4843-8030-0CFB9656EB19
//   ALERT   D96E0002-...  read + notify   UTF-8 "TYPE,id,conf,t_s"   (<= 20 bytes)
//   STATUS  D96E0003-...  read + notify   UTF-8 "ST,state,batt,up_s" (<= 20 bytes)
//   CONTROL D96E0004-...  read + write    UTF-8 "TEST" | "ACK" | "CANCEL" (read: last written)
// Plus the standard Battery (0x180F) and Device Information (0x180A) services.
#pragma once
#include <Arduino.h>

namespace SynapBLE {

constexpr const char* DEVICE_NAME = "Glen";
constexpr size_t MAX_PAYLOAD = 20;  // fits the default 23-byte ATT MTU on any phone

void begin();

bool connected();
bool alertSubscribed();
// HCI reason of the most recent disconnect (0x13 remote user terminated, 0x08 supervision
// timeout, 0x3E failed to establish, ...); 0 before the first disconnect.
uint8_t lastDisconnectReason();

// Stores the payload so a later read returns it and notifies if a central is subscribed.
// type is one of PRE, EVT, CLR, CAN, TST, FLT. Returns true if a notification was sent.
bool sendAlert(const char* type, uint16_t id, uint8_t conf, uint32_t t_s);

// battPct < 0 is sent as "-" (no battery reading).
bool sendStatus(uint8_t state, int battPct, uint32_t up_s);

void setBattery(uint8_t pct);

// Copies the oldest pending CONTROL write into out (NUL-terminated, upper-cased, trimmed).
// Writes arrive in the BLE task; the application drains them from its own loop.
bool pollCommand(char* out, size_t len);

}  // namespace SynapBLE
