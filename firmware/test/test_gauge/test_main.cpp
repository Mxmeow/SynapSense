// Host unit tests for SynapGauge: pio test -e native
//
// The "no cell" trace is the VBAT pattern measured on our XIAO on USB power without a LiPo
// (1 Hz equivalent of the #STAT vbat= readings: jumps between ~3.73 V and ~4.12 V).
#include <SynapGauge.h>
#include <unity.h>

using synap::BatteryGauge;

void setUp() {}
void tearDown() {}

static void feed(BatteryGauge& g, int mv, int n) {
  for (int i = 0; i < n; i++) g.add(mv);
}

void test_unknown_until_enough_samples() {
  BatteryGauge g;
  feed(g, 3900, BatteryGauge::MIN_SAMPLES - 1);
  TEST_ASSERT_EQUAL_INT(-1, g.percent());
  g.add(3900);
  TEST_ASSERT_EQUAL_INT(66, g.percent());
}

void test_steady_cell_maps_linearly() {
  BatteryGauge g;
  feed(g, 3750, BatteryGauge::WINDOW);
  TEST_ASSERT_EQUAL_INT(3750, g.milliVolts());
  TEST_ASSERT_EQUAL_INT(50, g.percent());
}

void test_clamps_to_0_and_100() {
  BatteryGauge full, low;
  feed(full, 4250, BatteryGauge::WINDOW);
  feed(low, 3100, BatteryGauge::WINDOW);
  TEST_ASSERT_EQUAL_INT(100, full.percent());
  TEST_ASSERT_EQUAL_INT(0, low.percent());
}

void test_small_noise_and_sag_still_a_cell() {
  BatteryGauge g;
  for (int i = 0; i < BatteryGauge::WINDOW; i++) g.add(3800 + (i % 3) * 20 - (i % 7 == 0 ? 60 : 0));
  TEST_ASSERT_NOT_EQUAL(-1, g.percent());
}

void test_usb_without_cell_reads_unknown() {
  // Measured: 5 s apart, 4130 4109 4118 3733 4112 3739 3748 3745 3727 3751
  const int trace[] = {4130, 4109, 4118, 3733, 4112, 3739, 3748, 3745, 3727, 3751};
  BatteryGauge g;
  for (int rep = 0; rep < 3; rep++)
    for (int mv : trace) {
      g.add(mv);
      g.add(mv);  // sampled at 1 Hz, each level lasts several samples
      g.add(mv);
    }
  TEST_ASSERT_EQUAL_INT(-1, g.milliVolts());
  TEST_ASSERT_EQUAL_INT(-1, g.percent());
}

void test_recovers_after_swing_leaves_window() {
  BatteryGauge g;
  feed(g, 4120, 5);
  feed(g, 3730, 5);
  TEST_ASSERT_EQUAL_INT(-1, g.percent());
  feed(g, 3900, BatteryGauge::WINDOW);  // a cell was plugged in and has settled
  TEST_ASSERT_EQUAL_INT(66, g.percent());
}

void test_long_low_plateau_after_high_reads_unknown() {
  // The longest single level measured was about 25 s; 40 s still sees the earlier jump.
  BatteryGauge g;
  feed(g, 4110, 5);
  feed(g, 3725, 40);
  TEST_ASSERT_EQUAL_INT(-1, g.percent());
}

void test_nothing_connected_reads_unknown() {
  BatteryGauge g;
  feed(g, 40, BatteryGauge::WINDOW);
  TEST_ASSERT_EQUAL_INT(-1, g.percent());
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_unknown_until_enough_samples);
  RUN_TEST(test_steady_cell_maps_linearly);
  RUN_TEST(test_clamps_to_0_and_100);
  RUN_TEST(test_small_noise_and_sag_still_a_cell);
  RUN_TEST(test_usb_without_cell_reads_unknown);
  RUN_TEST(test_recovers_after_swing_leaves_window);
  RUN_TEST(test_long_low_plateau_after_high_reads_unknown);
  RUN_TEST(test_nothing_connected_reads_unknown);
  return UNITY_END();
}
