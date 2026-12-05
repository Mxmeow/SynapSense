// SynapBattery - LiPo voltage estimate on the XIAO nRF52840 Sense.
// Divider 1 M over 510 k into P0.31 (PIN_VBAT), enabled by holding P0.14 (VBAT_ENABLE) LOW.
#pragma once
#include <Arduino.h>

namespace SynapBattery {

// Configures the pins. VBAT_ENABLE stays LOW: HIGH would expose P0.31 to the full cell voltage.
void begin();
int milliVolts();
// 0..100 from a linear 3.3-4.2 V map, or -1 if nothing plausible is connected. Only an
// estimate: on USB power without a cell this reads the charger output.
int percent(int mv);

}  // namespace SynapBattery
