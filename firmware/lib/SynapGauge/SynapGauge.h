// SynapGauge - battery level from VBAT samples, and whether a cell is connected at all.
//
// Pure C++ with no Arduino dependency, so the host tests (pio test -e native) cover it.
//
// Why "is a cell connected" needs logic: on USB power without a LiPo, the XIAO's charger
// (BQ25101) keeps probing for a cell, and VBAT jumps between about 3.73 V and 4.12 V every
// 5-30 s (measured on our board: one level held about 25 s). A single reading looks like a
// plausible 47 % or 90 %. A real cell never moves that fast, so a large swing inside the
// window means "no cell". The window is about twice the longest level seen.
#pragma once
#include <stdint.h>

namespace synap {

class BatteryGauge {
 public:
  static constexpr uint8_t WINDOW = 60;         // samples kept: 60 s at the 1 Hz sample rate
  static constexpr uint8_t MIN_SAMPLES = 30;    // before the first estimate (30 s after boot)
  static constexpr int MAX_SWING_MV = 150;      // max-min above this: no cell (charger probing)
  static constexpr int MIN_PLAUSIBLE_MV = 2500; // below this: nothing connected
  static constexpr int EMPTY_MV = 3300;         // 0 %
  static constexpr int FULL_MV = 4200;          // 100 %

  void add(int mv);
  // Mean over the window in mV, or -1 while there is no trustworthy cell reading.
  int milliVolts() const;
  // 0..100 from a linear EMPTY_MV..FULL_MV map of milliVolts(), or -1 like milliVolts().
  int percent() const;

 private:
  int16_t samples_[WINDOW] = {};
  uint8_t count_ = 0;
  uint8_t next_ = 0;
};

}  // namespace synap
