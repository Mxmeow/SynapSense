#include "SynapBattery.h"

namespace SynapBattery {

void begin() {
  pinMode(VBAT_ENABLE, OUTPUT);
  digitalWrite(VBAT_ENABLE, LOW);
  analogReadResolution(12);
}

int milliVolts() {
  uint32_t raw = analogRead(PIN_VBAT);
  return (int)(raw * 3600UL / 4095UL * 1510UL / 510UL);
}

}  // namespace SynapBattery
