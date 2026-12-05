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

int percent(int mv) {
  if (mv < 2500) return -1;
  int pct = (mv - 3300) * 100 / (4200 - 3300);
  return constrain(pct, 0, 100);
}

}  // namespace SynapBattery
