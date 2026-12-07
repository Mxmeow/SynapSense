#include "SynapGauge.h"

namespace synap {

void BatteryGauge::add(int mv) {
  if (mv < 0) mv = 0;
  if (mv > 32767) mv = 32767;
  samples_[next_] = (int16_t)mv;
  next_ = (uint8_t)((next_ + 1) % WINDOW);
  if (count_ < WINDOW) count_++;
}

// A real cell's voltage changes slowly, so the mean of the last minute is a steady reading.
// With no cell, the charger keeps probing and the reading jumps by hundreds of mV, so a wide
// spread in the window means "no battery" (-1) instead of a made-up percentage.
int BatteryGauge::milliVolts() const {
  if (count_ < MIN_SAMPLES) return -1;
  int lo = samples_[0], hi = samples_[0];
  long sum = 0;
  for (uint8_t i = 0; i < count_; i++) {
    int v = samples_[i];
    if (v < lo) lo = v;
    if (v > hi) hi = v;
    sum += v;
  }
  if (hi - lo > MAX_SWING_MV) return -1;
  int mean = (int)(sum / count_);
  return mean < MIN_PLAUSIBLE_MV ? -1 : mean;
}

int BatteryGauge::percent() const {
  int mv = milliVolts();
  if (mv < 0) return -1;
  int pct = (mv - EMPTY_MV) * 100 / (FULL_MV - EMPTY_MV);
  return pct < 0 ? 0 : (pct > 100 ? 100 : pct);
}

}  // namespace synap
