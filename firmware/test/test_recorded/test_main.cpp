// Replays motion recorded on the board (worn on the wrist, check_serial.py scenario runs) through
// the detector with its shipped defaults. Unlike test_detector's synthetic signals, these are real
// IMU streams, so they pin the tuning to measured motion. Regenerate fixtures with
// tests/make_fixtures.py; each file starts WARMUP before the scenario so the window is full.
#include <SynapDetect.h>
#include <unity.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <string>
#include <vector>

using synap::Detector;
using synap::Transition;

namespace {

struct Recording {
  float fs = 0;
  int start = 0;  // sample index of scenario t = 0
  std::vector<float> rows;  // ax, ay, az, gx, gy, gz per sample
  size_t samples() const { return rows.size() / 6; }
};

struct Replay {
  int pre = 0, evt = 0, clr = 0;
  float firstEvt = -1;  // scenario seconds
  int longestHot = 0;
};

std::string fixtureDir() {
  // pio test runs from the project directory; fall back to this file's location.
  FILE* f = fopen("test/fixtures/seizure.csv", "r");
  if (f) {
    fclose(f);
    return "test/fixtures/";
  }
  std::string here = __FILE__;
  return here.substr(0, here.rfind('/')) + "/../fixtures/";
}

Recording load(const char* scenario) {
  Recording r;
  std::string path = fixtureDir() + scenario + ".csv";
  FILE* f = fopen(path.c_str(), "r");
  if (!f) {
    std::string msg = "missing fixture " + path;
    TEST_FAIL_MESSAGE(msg.c_str());
  }
  char line[256];
  while (fgets(line, sizeof(line), f)) {
    if (line[0] == '#') {
      const char* p = strstr(line, "fs=");
      if (p) r.fs = strtof(p + 3, nullptr);
      p = strstr(line, "start=");
      if (p) r.start = atoi(p + 6);
      continue;
    }
    float v[6];
    if (sscanf(line, "%f,%f,%f,%f,%f,%f", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) == 6) {
      r.rows.insert(r.rows.end(), v, v + 6);
    }
  }
  fclose(f);
  TEST_ASSERT_TRUE_MESSAGE(r.fs > 0 && r.samples() > (size_t)r.start, "fixture header or data missing");
  return r;
}

Replay replay(const char* scenario) {
  Recording rec = load(scenario);
  Detector d;
  d.begin(rec.fs);
  Replay out;
  int hotRun = 0;
  for (size_t i = 0; i < rec.samples(); i++) {
    const float* s = &rec.rows[i * 6];
    if (!d.push(s[0], s[1], s[2], s[3], s[4], s[5])) continue;
    hotRun = d.features().hot ? hotRun + 1 : 0;
    if (hotRun > out.longestHot) out.longestHot = hotRun;
    float t = ((float)i - rec.start) / rec.fs;
    switch (d.transition()) {
      case Transition::PreAlert: out.pre++; break;
      case Transition::Confirmed:
        if (out.evt++ == 0) out.firstEvt = t;
        break;
      case Transition::Cleared: out.clr++; break;
      default: break;
    }
  }
  char buf[160];
  snprintf(buf, sizeof(buf), "%s: PRE %d, EVT %d (first at %.1f s), CLR %d, longest hot run %d s", scenario,
           out.pre, out.evt, out.firstEvt, out.clr, out.longestHot);
  TEST_MESSAGE(buf);
  return out;
}

void expect_no_event(const char* scenario) {
  Replay r = replay(scenario);
  TEST_ASSERT_EQUAL_MESSAGE(0, r.evt, "no #EVT for everyday motion");
}

// One event, confirmed within 20 s (D6) of the moment the jerking starts.
void expect_one_event(const char* scenario, float jerkOnsetS) {
  Replay r = replay(scenario);
  TEST_ASSERT_EQUAL_MESSAGE(1, r.evt, "exactly one #EVT");
  TEST_ASSERT_TRUE_MESSAGE(r.firstEvt > jerkOnsetS && r.firstEvt - jerkOnsetS <= 20.0f,
                           "#EVT within 20 s of the jerking onset");
}

// Scenario timelines are check_serial.py SCENARIOS.
void test_recorded_seizure() { expect_one_event("seizure", 10); }
void test_recorded_tonic_clonic() { expect_one_event("tonic_clonic", 18); }  // tonic 10-18 s, clonic from 18 s
void test_recorded_short_shake() { expect_no_event("short_shake"); }
void test_recorded_desk() { expect_no_event("desk"); }
void test_recorded_walk() { expect_no_event("walk"); }
void test_recorded_impacts() { expect_no_event("impacts"); }
void test_recorded_run() { expect_no_event("run"); }
void test_recorded_brush() { expect_no_event("brush"); }
// Second round, recorded after retuning (gyroOn 250 dps, fLow 2.5 Hz).
void test_recorded_seizure_2() { expect_one_event("seizure_2", 10); }
void test_recorded_run_2() { expect_no_event("run_2"); }
// Known limitation, documented in REQUIREMENTS.md 4.3: very vigorous brushing (~4 Hz, 290-580 dps)
// overlaps the seizure features and raises an event. Printed, not asserted; the user cancels it
// during the pre-alert.
void test_recorded_brush_vigorous_characterisation() { replay("brush_vigorous"); }
// Known limitation, REQUIREMENTS.md 4.3: clonic jerking at ~2.2 Hz and ~190 dps (2026-12-07 run)
// sits below the 2.5 Hz / 250 dps thresholds, exactly where jogging was measured, and is missed.
// Printed, not asserted.
void test_recorded_tonic_clonic_slow_characterisation() { replay("tonic_clonic_slow"); }

}  // namespace

void setUp() {}
void tearDown() {}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_recorded_seizure);
  RUN_TEST(test_recorded_tonic_clonic);
  RUN_TEST(test_recorded_short_shake);
  RUN_TEST(test_recorded_desk);
  RUN_TEST(test_recorded_walk);
  RUN_TEST(test_recorded_impacts);
  RUN_TEST(test_recorded_run);
  RUN_TEST(test_recorded_brush);
  RUN_TEST(test_recorded_seizure_2);
  RUN_TEST(test_recorded_run_2);
  RUN_TEST(test_recorded_brush_vigorous_characterisation);
  RUN_TEST(test_recorded_tonic_clonic_slow_characterisation);
  return UNITY_END();
}
