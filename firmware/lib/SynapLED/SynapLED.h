// SynapLED - non-blocking RGB LED patterns for the REQUIREMENTS.md LED contract (L1-L6).
//
// A single FreeRTOS software timer steps through the active pattern and reprograms its
// own period for each step, so the CPU wakes only on LED edges, never polls.
#pragma once
#include <Arduino.h>

namespace SynapLED {

enum class Mode : uint8_t {
  Monitor,   // L2: 30 ms heartbeat every 5 s (green = BLE connected, blue = advertising)
  PreAlert,  // L3: red blinking at 2 Hz
  Alarm,     // L4: red solid
  Fault,     // L5: red / blue alternating at 1 Hz
};

// Runs the boot self-test (L1: red, green, blue, 150 ms each) then enters Monitor.
void begin();
void setMode(Mode m);
Mode mode();
void setLinkUp(bool connected);
// Pattern steps taken since boot. Rises in every mode (even Alarm re-arms each second), so
// #STAT led= shows the LED timer is alive (a frozen timer once left the LED stuck blue).
uint32_t steps();

}  // namespace SynapLED
