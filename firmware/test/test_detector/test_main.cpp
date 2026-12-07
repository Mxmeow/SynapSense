// Host unit tests for SynapDetect: pio test -e native
//
// Synthetic, deterministic motion profiles mirroring the REQUIREMENTS.md scenario table run
// through the exact detector code that ships on the XIAO. They prove the features, timing and
// state machine behave as designed on idealised signals; they do not prove that real seizures
// are detected. That is what tests/check_serial.py scenario <name> on the worn board is for.
#include <SynapDetect.h>
#include <math.h>
#include <stdio.h>
#include <unity.h>

#include <functional>
#include <vector>

using synap::Detector;
using synap::Features;
using synap::Transition;

namespace {

constexpr float FS = 54.03f;  // measured on our board
constexpr float PI_F = 3.14159265f;
// Seizure-like synthetic motion is scaled to what the board measured on the wrist (test_recorded):
// shaking to simulate a seizure gave 330-680 dps RMS, so 600 dps peak (~440 dps RMS) here.
constexpr float SHAKE_DPS = 600;

struct Motion {
  float a[3];
  float g[3];
};

// Deterministic pseudo-random numbers (xorshift) so every run is identical.
struct Rng {
  uint32_t s = 0x12345678;
  float uniform() {  // 0..1
    s ^= s << 13;
    s ^= s >> 17;
    s ^= s << 5;
    return (s & 0xFFFFFF) / 16777216.0f;
  }
  float gauss(float sd) {
    float u = uniform() + 1e-7f, v = uniform();
    return sd * sqrtf(-2 * logf(u)) * cosf(2 * PI_F * v);
  }
};

using Profile = std::function<Motion(float t, Rng& rng)>;

Motion still(Rng& rng) {
  // Gravity as our board lies on the table, plus sensor noise.
  return {{rng.gauss(0.004f), 0.10f + rng.gauss(0.004f), -0.99f + rng.gauss(0.004f)},
          {rng.gauss(0.3f), rng.gauss(0.3f), rng.gauss(0.3f)}};
}

Motion add(Motion m, float ax, float ay, float az, float gx, float gy, float gz) {
  m.a[0] += ax;
  m.a[1] += ay;
  m.a[2] += az;
  m.g[0] += gx;
  m.g[1] += gy;
  m.g[2] += gz;
  return m;
}

// Clonic jerking: a train of sharp flexion pulses whose rate slows from f0 to f1 over `dur`
// seconds, with jittered amplitude and timing, as in the clonic phase of a GTC seizure.
struct Clonic {
  float f0 = 5.0f, f1 = 2.0f, dur = 30, amp = 2.5f;
  std::vector<float> beats, amps;
  void build(Rng& rng) {
    float t = 0;
    while (t < dur) {
      beats.push_back(t);
      amps.push_back(amp * (0.8f + 0.4f * rng.uniform()));
      float f = f0 + (f1 - f0) * (t / dur);
      t += (1.0f / f) * (0.95f + 0.1f * rng.uniform());
    }
  }
  Motion at(float t, Rng& rng) const {
    Motion m = still(rng);
    for (size_t i = 0; i < beats.size(); i++) {
      float tau = t - beats[i];
      if (tau < 0) break;
      if (tau > 0.16f) continue;
      // 80 ms jerk, then an 80 ms rebound at half strength.
      float s = tau < 0.08f ? sinf(PI_F * tau / 0.08f) : -0.5f * sinf(PI_F * (tau - 0.08f) / 0.08f);
      m = add(m, amps[i] * s, 0.5f * amps[i] * s, 0.3f * amps[i] * s, 1000 * s, 300 * s, 160 * s);
    }
    return m;
  }
};

Motion shake(float t, float f, float amp, float gyro, Rng& rng) {
  float s = sinf(2 * PI_F * f * t), c = cosf(2 * PI_F * f * t);
  return add(still(rng), amp * s, 0.4f * amp * c, 0.2f * amp * s, gyro * c, 0.3f * gyro * s, 0);
}

struct Event {
  Transition tr;
  float t;
};

struct Run {
  std::vector<Event> events;
  int count(Transition tr) const {
    int n = 0;
    for (auto& e : events) n += e.tr == tr;
    return n;
  }
  float first(Transition tr) const {
    for (auto& e : events)
      if (e.tr == tr) return e.t;
    return -1;
  }
  float firstAfter(Transition tr, float t0) const {
    for (auto& e : events)
      if (e.tr == tr && e.t > t0) return e.t;
    return -1;
  }
};

// Runs a profile; if cancelAtPre, calls cancel() as soon as the pre-alert is raised.
Run simulate(float seconds, const Profile& p, bool cancelAtPre = false, uint32_t seed = 1) {
  Detector d;
  d.begin(FS);
  Rng rng;
  rng.s ^= seed * 0x9E3779B9u;
  Run run;
  int n = (int)(seconds * FS);
  for (int i = 0; i < n; i++) {
    float t = i / FS;
    Motion m = p(t, rng);
    if (d.push(m.a[0], m.a[1], m.a[2], m.g[0], m.g[1], m.g[2]) && d.transition() != Transition::None) {
      run.events.push_back({d.transition(), t});
      if (cancelAtPre && d.transition() == Transition::PreAlert && d.cancel()) {
        run.events.push_back({Transition::Cancelled, t});
      }
    }
  }
  return run;
}

void report(const char* name, const Run& r) {
  char buf[160];
  snprintf(buf, sizeof(buf), "%s: PRE %d, EVT %d (first at %.1f s), CAN %d, CLR %d", name,
           r.count(Transition::PreAlert), r.count(Transition::Confirmed), r.first(Transition::Confirmed),
           r.count(Transition::Cancelled), r.count(Transition::Cleared));
  TEST_MESSAGE(buf);
}

// ------------------------------------------------------------------ features

void test_features_sinusoid_frequency_and_rhythm() {
  for (float f : {3.0f, 4.0f, 5.0f, 7.0f}) {
    Detector d;
    d.begin(FS);
    Rng rng;
    for (int i = 0; i < 6 * FS; i++) {
      Motion m = shake(i / FS, f, 1.0f, 200, rng);
      d.push(m.a[0], m.a[1], m.a[2], m.g[0], m.g[1], m.g[2]);
    }
    char msg[64];
    snprintf(msg, sizeof(msg), "f=%.1f Hz domf=%.2f rhythm=%.2f", f, d.features().domf, d.features().rhythm);
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.05f * f + 0.1f, f, d.features().domf, msg);
    TEST_ASSERT_TRUE_MESSAGE(d.features().rhythm > 0.8f, msg);
  }
}

void test_features_slow_rhythm_out_of_band() {
  // 2 Hz is below fLow (jogging arm swing measured ~2.3 Hz), so it must not count as clonic rhythm.
  Detector d;
  d.begin(FS);
  Rng rng;
  for (int i = 0; i < 6 * FS; i++) {
    Motion m = shake(i / FS, 2.0f, 1.0f, SHAKE_DPS, rng);
    d.push(m.a[0], m.a[1], m.a[2], m.g[0], m.g[1], m.g[2]);
  }
  // The FFT reports the true 2 Hz (before, domf could only read inside the band); the hop is not
  // hot because there is no rhythm inside the band.
  char msg[64];
  snprintf(msg, sizeof(msg), "domf=%.2f", d.features().domf);
  TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.2f, 2.0f, d.features().domf, msg);
  TEST_ASSERT_FALSE(d.features().hot);
}

// Runs 6 s of a 4 Hz, 1 g swing along `dir` (unit vector) on top of gravity, returns the features.
Features swingAlong(float dx, float dy, float dz) {
  Detector d;
  d.begin(FS);
  Rng rng;
  for (int i = 0; i < 6 * FS; i++) {
    float t = i / FS, s = sinf(2 * PI_F * 4.0f * t), c = cosf(2 * PI_F * 4.0f * t);
    Motion m = add(still(rng), dx * s, dy * s, dz * s, SHAKE_DPS * c, 0, 0);
    d.push(m.a[0], m.a[1], m.a[2], m.g[0], m.g[1], m.g[2]);
  }
  return d.features();
}

void test_features_orientation_invariant() {
  // REQUIREMENTS 4.4: the same swing must give the same features whichever way the wrist points,
  // including perpendicular to gravity (where |a| barely changes) and along it. An analysis of one
  // axis, of |a|, or of |a - mean| would fail at least one of these.
  const float r = 0.70710678f;
  const float dirs[4][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {r, 0, r}};
  Features ref = swingAlong(1, 0, 0);
  for (auto& v : dirs) {
    Features f = swingAlong(v[0], v[1], v[2]);
    char msg[96];
    snprintf(msg, sizeof(msg), "dir (%.2f,%.2f,%.2f): domf=%.2f rhythm=%.2f arms=%.3f energy=%.3f", v[0], v[1], v[2],
             f.domf, f.rhythm, f.accelRms, f.energy);
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.15f, 4.0f, f.domf, msg);
    TEST_ASSERT_TRUE_MESSAGE(f.rhythm > 0.8f, msg);
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.03f * ref.accelRms, ref.accelRms, f.accelRms, msg);
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.03f * ref.energy, ref.energy, f.energy, msg);
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.03f * ref.jerk, ref.jerk, f.jerk, msg);
  }
}

void test_features_euclidean_units() {
  // A 1 g sine along one axis at 3 Hz: energy = A^2/2 = 0.5 g^2, p2p = 2A = 2 g, and
  // jerk = RMS of da/dt = A * 2*pi*f / sqrt(2) = 13.3 g/s (first difference: 2 fs sin(pi f/fs)).
  Detector d;
  d.begin(FS);
  Rng rng;
  for (int i = 0; i < 6 * FS; i++) {
    Motion m = add(still(rng), sinf(2 * PI_F * 3.0f * i / FS), 0, 0, 0, 0, 0);
    d.push(m.a[0], m.a[1], m.a[2], m.g[0], m.g[1], m.g[2]);
  }
  const Features& f = d.features();
  float jerk = 2 * FS * sinf(PI_F * 3.0f / FS) / sqrtf(2.0f);
  char msg[96];
  snprintf(msg, sizeof(msg), "energy=%.3f p2p=%.3f jerk=%.2f (expect %.2f)", f.energy, f.p2p, f.jerk, jerk);
  TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.02f, 0.5f, f.energy, msg);
  TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.05f, 2.0f, f.p2p, msg);
  TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.03f * jerk, jerk, f.jerk, msg);
}

void test_features_intensity_units() {
  Detector d;
  d.begin(FS);
  Rng rng;
  for (int i = 0; i < 6 * FS; i++) {
    Motion m = shake(i / FS, 3.0f, 1.0f, 200, rng);
    d.push(m.a[0], m.a[1], m.a[2], m.g[0], m.g[1], m.g[2]);
  }
  // Amplitudes 1.0, 0.4, 0.2 g -> RMS sqrt((1+0.16+0.04)/2) = 0.775 g.
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.775f, d.features().accelRms);
  // 200 and 60 dps -> RMS sqrt((40000+3600)/2) = 147.6 dps.
  TEST_ASSERT_FLOAT_WITHIN(5.0f, 147.6f, d.features().gyroRms);
}

void test_features_rest_is_cold_and_arrhythmic() {
  Detector d;
  d.begin(FS);
  Rng rng;
  for (int i = 0; i < 10 * FS; i++) {
    Motion m = still(rng);
    d.push(m.a[0], m.a[1], m.a[2], m.g[0], m.g[1], m.g[2]);
  }
  TEST_ASSERT_TRUE(d.features().cold);
  TEST_ASSERT_FALSE(d.features().hot);
  TEST_ASSERT_TRUE(d.features().rhythm < 0.4f);
  TEST_ASSERT_TRUE(d.features().score < 20);
}

// ------------------------------------------------------------------ MUST scenarios

void test_rest_no_alerts() {
  Run r = simulate(60, [](float, Rng& rng) { return still(rng); });
  report("rest", r);
  TEST_ASSERT_EQUAL(0, r.count(Transition::PreAlert));
  TEST_ASSERT_EQUAL(0, r.count(Transition::Confirmed));
}

void test_desk_no_alerts() {
  Run r = simulate(60, [](float t, Rng& rng) {
    // Typing: small fast taps; every 7 s a 1 s reach for the phone.
    Motion m = add(still(rng), rng.gauss(0.04f), rng.gauss(0.04f), rng.gauss(0.04f), rng.gauss(15), rng.gauss(15),
                   rng.gauss(15));
    float ph = fmodf(t, 7.0f);
    if (ph < 1.0f) m = add(m, 0.3f * sinf(PI_F * ph), 0.2f * sinf(PI_F * ph), 0, 80 * sinf(PI_F * ph), 0, 0);
    return m;
  });
  report("desk", r);
  TEST_ASSERT_EQUAL(0, r.count(Transition::Confirmed));
}

void test_walk_no_alerts() {
  Run r = simulate(60, [](float t, Rng& rng) {
    float sw = sinf(2 * PI_F * 0.9f * t), st = sinf(2 * PI_F * 1.8f * t);
    return add(still(rng), 0.3f * sw, 0.1f * st, 0.2f * st, 20 * st, 90 * sw, 15 * sw);
  });
  report("walk", r);
  TEST_ASSERT_EQUAL(0, r.count(Transition::Confirmed));
}

void test_impacts_no_alerts() {
  Run r = simulate(30, [](float t, Rng& rng) {
    float tau = fmodf(t, 5.0f) - 2.5f;  // one slap every 5 s
    Motion m = still(rng);
    if (tau >= 0 && tau < 0.15f) {
      float k = expf(-tau / 0.03f) * cosf(2 * PI_F * 25 * tau);
      m = add(m, 1.0f * k, 0.5f * k, 4.0f * k, 200 * k, 100 * k, 50 * k);
    }
    return m;
  });
  report("impacts", r);
  TEST_ASSERT_EQUAL(0, r.count(Transition::PreAlert));
  TEST_ASSERT_EQUAL(0, r.count(Transition::Confirmed));
}

void test_short_shake_no_event() {
  Run r = simulate(40, [](float t, Rng& rng) {
    return (t >= 10 && t < 15) ? shake(t, 4.0f, 2.0f, SHAKE_DPS, rng) : still(rng);
  });
  report("short_shake", r);
  TEST_ASSERT_EQUAL(0, r.count(Transition::Confirmed));
}

void check_one_episode(const char* name, const Run& r, float onset, float offset) {
  report(name, r);
  TEST_ASSERT_EQUAL_MESSAGE(1, r.count(Transition::Confirmed), "exactly one event");
  float evt = r.first(Transition::Confirmed);
  float pre = r.first(Transition::PreAlert);
  TEST_ASSERT_TRUE_MESSAGE(pre >= onset && pre <= evt, "pre-alert precedes the event");
  TEST_ASSERT_TRUE_MESSAGE(evt - onset <= 20.0f, "event within 20 s of onset (D6)");
  float clr = r.firstAfter(Transition::Cleared, offset);
  TEST_ASSERT_TRUE_MESSAGE(clr > 0 && clr - offset <= 30.0f, "cleared within 30 s after motion stops (D5)");
}

void test_seizure_clonic_detected_once() {
  static Clonic c;
  static bool built = false;
  Rng br;
  if (!built) c.build(br), built = true;
  Run r = simulate(70, [](float t, Rng& rng) { return (t >= 10 && t < 40) ? c.at(t - 10, rng) : still(rng); });
  check_one_episode("seizure (clonic jerks 5->2 Hz)", r, 10, 40);
}

void test_seizure_simulated_by_shaking_detected_once() {
  // How a person simulates a seizure for check_serial.py scenario seizure.
  Run r = simulate(70, [](float t, Rng& rng) {
    return (t >= 10 && t < 40) ? shake(t, 4.0f, 1.5f, SHAKE_DPS, rng) : still(rng);
  });
  check_one_episode("seizure (operator shaking 4 Hz)", r, 10, 40);
}

void test_tonic_clonic_detected_once() {
  static Clonic c;
  static bool built = false;
  Rng br;
  if (!built) c.build(br), built = true;
  Run r = simulate(80, [](float t, Rng& rng) {
    if (t >= 10 && t < 18) {  // tonic: rigid arm with a fine 10 Hz tremor
      float s = sinf(2 * PI_F * 10 * t);
      return add(still(rng), 0.08f * s, 0.05f * s, 0, 20 * s, 10 * s, 0);
    }
    return (t >= 18 && t < 48) ? c.at(t - 18, rng) : still(rng);
  });
  check_one_episode("tonic_clonic", r, 18, 48);
}

void test_long_seizure_single_event() {
  Run r = simulate(150, [](float t, Rng& rng) {
    return (t >= 10 && t < 130) ? shake(t, 3.0f + 1.5f * sinf(t / 20), 1.5f, SHAKE_DPS, rng) : still(rng);
  });
  check_one_episode("long seizure 120 s", r, 10, 130);
}

void test_brief_pause_stays_one_event() {
  Run r = simulate(80, [](float t, Rng& rng) {
    bool on = (t >= 10 && t < 25) || (t >= 28 && t < 45);  // 3 s pause mid-seizure
    return on ? shake(t, 4.0f, 1.5f, SHAKE_DPS, rng) : still(rng);
  });
  check_one_episode("seizure with a 3 s pause", r, 10, 45);
}

void test_lull_resumes_same_event() {
  // An 8 s lull clears the alarm (5 cold hops) but jerking resumes before the cooldown ends:
  // still one event (D5), with a second #CLR when it finally stops.
  Run r = simulate(90, [](float t, Rng& rng) {
    bool on = (t >= 10 && t < 35) || (t >= 43 && t < 60);
    return on ? shake(t, 4.0f, 1.5f, SHAKE_DPS, rng) : still(rng);
  });
  report("seizure with an 8 s lull", r);
  TEST_ASSERT_EQUAL(1, r.count(Transition::Confirmed));
  TEST_ASSERT_EQUAL(1, r.count(Transition::Resumed));
  TEST_ASSERT_EQUAL(2, r.count(Transition::Cleared));
}

void test_two_episodes_two_events() {
  Run r = simulate(160, [](float t, Rng& rng) {
    bool on = (t >= 10 && t < 40) || (t >= 100 && t < 130);
    return on ? shake(t, 4.0f, 1.5f, SHAKE_DPS, rng) : still(rng);
  });
  report("two episodes 60 s apart", r);
  TEST_ASSERT_EQUAL(2, r.count(Transition::Confirmed));
}

void test_user_cancel_prevents_event() {
  Run r = simulate(60, [](float t, Rng& rng) {
    return (t >= 10 && t < 40) ? shake(t, 4.0f, 1.5f, SHAKE_DPS, rng) : still(rng);
  }, true);
  report("cancel at pre-alert", r);
  TEST_ASSERT_EQUAL(1, r.count(Transition::PreAlert));
  TEST_ASSERT_EQUAL(0, r.count(Transition::Confirmed));
}

void test_vigorous_arrhythmic_motion_no_event() {
  // Strong but irregular movement (flailing, rummaging, dressing): intense enough to pass the
  // intensity and rotation gates, so only the rhythm gate stands between it and an alarm (D3).
  struct Ar {
    float x[6] = {0, 0, 0, 0, 0, 0};
  };
  static Ar ar;
  ar = Ar();
  Run r = simulate(60, [](float t, Rng& rng) {
    if (t < 10 || t >= 40) return still(rng);
    // AR(1) noise: exponentially decaying autocorrelation, no periodic peak.
    const float k = 0.8f;
    const float sd[6] = {0.75f, 0.75f, 0.75f, 180, 180, 180};
    for (int i = 0; i < 6; i++) ar.x[i] = k * ar.x[i] + rng.gauss(sd[i] * sqrtf(1 - k * k));
    return add(still(rng), ar.x[0], ar.x[1], ar.x[2], ar.x[3], ar.x[4], ar.x[5]);
  });
  report("vigorous arrhythmic motion", r);
  TEST_ASSERT_EQUAL(0, r.count(Transition::Confirmed));
}

void test_vigorous_quasi_rhythmic_motion_no_event() {
  // Strong motion with a weak, wandering 4 Hz tendency (rummaging, scrubbing a pan): an AR(2)
  // process whose autocorrelation peaks inside the clonic band at only ~0.25. Intensity,
  // rotation and dominant frequency all qualify, so only the rhythm threshold rejects it (D3).
  struct Ar2 {
    float x1[6] = {0, 0, 0, 0, 0, 0}, x2[6] = {0, 0, 0, 0, 0, 0};
  };
  static Ar2 ar;
  ar = Ar2();
  const float theta = 2 * PI_F * 4.0f / FS, rr = 0.90f;
  const float p1 = 2 * rr * cosf(theta), p2 = -rr * rr;
  // Stationary variance of AR(2) per unit innovation variance.
  const float var1 = (1 - p2) / ((1 + p2) * ((1 - p2) * (1 - p2) - p1 * p1));
  static float k1, k2;
  k1 = p1, k2 = p2;
  static float innov;
  innov = 1.0f / sqrtf(var1);
  Run r = simulate(60, [](float t, Rng& rng) {
    if (t < 10 || t >= 40) return still(rng);
    const float sd[6] = {1.0f, 1.0f, 1.0f, SHAKE_DPS / 1.5f, SHAKE_DPS / 1.5f, SHAKE_DPS / 1.5f};
    float v[6];
    for (int i = 0; i < 6; i++) {
      float x = k1 * ar.x1[i] + k2 * ar.x2[i] + rng.gauss(sd[i] * innov);
      ar.x2[i] = ar.x1[i];
      ar.x1[i] = x;
      v[i] = x;
    }
    return add(still(rng), v[0], v[1], v[2], v[3], v[4], v[5]);
  });
  report("vigorous quasi-rhythmic motion", r);
  TEST_ASSERT_EQUAL(0, r.count(Transition::Confirmed));
}

void test_weak_shaking_below_threshold_no_event() {
  Run r = simulate(60, [](float t, Rng& rng) {
    return (t >= 10 && t < 40) ? shake(t, 4.0f, 0.3f, 60, rng) : still(rng);
  });
  report("gentle 4 Hz hand motion", r);
  TEST_ASSERT_EQUAL(0, r.count(Transition::Confirmed));
}

// ------------------------------------------------------------------ SHOULD scenarios
// Characterisation only: these print what the detector does; they do not assert. Rhythmic
// daily activities overlap the clonic band, which is the known limitation of wrist-only GTC
// detection. Real runs (scenario run / brush) decide what goes in the PDF.

void test_characterise_running() {
  Run r = simulate(60, [](float t, Rng& rng) {
    float step = sinf(2 * PI_F * 2.7f * t), arm = sinf(2 * PI_F * 1.35f * t);
    return add(still(rng), 0.6f * arm, 0.3f * step, 1.0f * step + 0.3f * sinf(4 * PI_F * 2.7f * t), 60 * step,
               250 * arm, 40 * arm);
  });
  report("CHARACTERISATION running", r);
}

void test_characterise_brushing() {
  Run r = simulate(60, [](float t, Rng& rng) {
    float s = sinf(2 * PI_F * 4.5f * t);
    return add(still(rng), 0.5f * s, 0.15f * s, 0, 20 * s, 30 * s, 120 * s);
  });
  report("CHARACTERISATION brushing teeth", r);
}

}  // namespace

void setUp() {}
void tearDown() {}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_features_sinusoid_frequency_and_rhythm);
  RUN_TEST(test_features_slow_rhythm_out_of_band);
  RUN_TEST(test_features_orientation_invariant);
  RUN_TEST(test_features_euclidean_units);
  RUN_TEST(test_features_intensity_units);
  RUN_TEST(test_features_rest_is_cold_and_arrhythmic);
  RUN_TEST(test_rest_no_alerts);
  RUN_TEST(test_desk_no_alerts);
  RUN_TEST(test_walk_no_alerts);
  RUN_TEST(test_impacts_no_alerts);
  RUN_TEST(test_short_shake_no_event);
  RUN_TEST(test_seizure_clonic_detected_once);
  RUN_TEST(test_seizure_simulated_by_shaking_detected_once);
  RUN_TEST(test_tonic_clonic_detected_once);
  RUN_TEST(test_long_seizure_single_event);
  RUN_TEST(test_brief_pause_stays_one_event);
  RUN_TEST(test_lull_resumes_same_event);
  RUN_TEST(test_two_episodes_two_events);
  RUN_TEST(test_user_cancel_prevents_event);
  RUN_TEST(test_vigorous_arrhythmic_motion_no_event);
  RUN_TEST(test_vigorous_quasi_rhythmic_motion_no_event);
  RUN_TEST(test_weak_shaking_below_threshold_no_event);
  RUN_TEST(test_characterise_running);
  RUN_TEST(test_characterise_brushing);
  return UNITY_END();
}
