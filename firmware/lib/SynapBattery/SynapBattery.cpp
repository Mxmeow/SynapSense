#include "SynapBattery.h"

namespace SynapBattery {

// The battery (up to 4.2 V) is above what the ADC can read, so the XIAO measures it through a
// resistor divider (1 M and 510 k) that scales it by 510 / 1510. Driving VBAT_ENABLE low connects
// the divider.
void begin() {
  pinMode(VBAT_ENABLE, OUTPUT);
  digitalWrite(VBAT_ENABLE, LOW);
  analogReadResolution(12);
}

// raw / 4095 * 3600 mV is the voltage at the ADC pin (12-bit reading, 3.6 V reference); times
// 1510 / 510 undoes the divider.
int milliVolts() {
  uint32_t raw = analogRead(PIN_VBAT);
  return (int)(raw * 3600UL / 4095UL * 1510UL / 510UL);
}

}  // namespace SynapBattery
