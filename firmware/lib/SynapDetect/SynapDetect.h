// SynapDetect - generalized tonic-clonic (GTC) seizure detector. Pure C++ (no Arduino), so the
// same code also runs in the host unit tests.
//
// Every second (one "hop") it looks at the last 4.7 s. A hop is HOT when all three hold:
//   strength  RMS of acceleration with gravity removed      >= accelOn
//   rotation  RMS of angular rate                           >= gyroOn
//   rhythm    3-axis autocorrelation peak at 2.5-8 Hz       >= rhythmOn
// x, y and z are combined as a vector, never analysed one by one or as |a|: a wrist turns, and
// |a| would report twice the true jerk frequency. domf (FFT), energy, p2p and jerk are reported
// for plotting but do not decide anything.
//
// States (counts are in hops = seconds):
//   MONITOR  --3 hot in a row-->        CANDIDATE (pre-alert)
//   CANDIDATE --10 hot in total-->      ALARM (event)      or --2 cold--> MONITOR (cancelled)
//   ALARM    --5 cold in a row-->       COOLDOWN           --3 hot--> ALARM (same event)
//   COOLDOWN --30 cold in a row-->      MONITOR
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace synap {

// Every tunable number of the detector, in one place.
struct DetectorConfig {
  float fLow = 2.5f;          // Hz, slowest jerking counted (jogging cadence measured ~2.3 Hz)
  float fHigh = 8.0f;         // Hz, fastest
  float domfSearchLo = 1.0f;  // Hz, FFT peak search range for the reported domf: wider than the
  float domfSearchHi = 12.0f; //     band so out-of-band motion shows its true frequency
  float accelOn = 0.6f;       // g RMS of dynamic acceleration for a hot hop
  float accelOff = 0.25f;     // g RMS below which a hop is cold (motion stopped)
  float gyroOn = 250.0f;      // dps RMS for a hot hop (measured: seizure >= 330, brushing/jogging ~180-210)
  float rhythmOn = 0.4f;      // 0..1 autocorrelation peak for a hot hop
  uint16_t preHops = 3;       // consecutive hot hops to raise the pre-alert
  uint16_t confirmHops = 10;  // hot hops in total (incl. preHops) to confirm the event
  uint16_t cancelColdHops = 2;   // consecutive cold hops that end a pre-alert
  uint16_t candidateMaxHops = 40;  // a pre-alert that never confirms expires
  uint16_t clearHops = 5;     // consecutive cold hops that end an alarm
  uint16_t cooldownHops = 30; // consecutive cold hops before a new event may start
};

enum class State : uint8_t { Monitor = 0, Candidate = 1, Alarm = 2, Cooldown = 3 };

enum class Transition : uint8_t {
  None,
  PreAlert,     // Monitor -> Candidate
  Confirmed,    // Candidate -> Alarm (new event)
  Cancelled,    // Candidate -> Monitor (motion subsided or user cancel)
  Cleared,      // Alarm -> Cooldown
  Resumed,      // Cooldown -> Alarm (same event)
  Rearmed,      // Cooldown -> Monitor
};

struct Features {
  float energy = 0;    // mean squared Euclidean distance |a - mean(a)|^2 over the window, g^2
  float p2p = 0;       // 2 x the largest |a - mean(a)| over the window, g (peak-to-peak of a swing)
  float domf = 0;      // dominant frequency of the 3-axis acceleration spectrum (FFT), Hz; 0 if none
  float rhythm = 0;    // autocorrelation peak in the clonic band, 0..1
  float rhythmf = 0;   // frequency of that peak (autocorrelation lag), Hz
  float accelRms = 0;  // RMS of |a - mean(a)| over the last hop, g
  float gyroRms = 0;   // RMS of |w| over the last hop, dps
  float jerk = 0;      // RMS of |da/dt| over the last hop, g/s
  uint8_t score = 0;   // 0..100; 50 when every feature sits exactly at its threshold
  bool hot = false;
  bool cold = false;
};

class Detector {
 public:
  static constexpr uint16_t WINDOW = 256;  // samples (~4.7 s at 54 Hz)
  static constexpr uint16_t MAX_HOP = 128;

  // fs is the measured sample rate. hop = round(fs) samples, i.e. one decision per second.
  void begin(float fs, const DetectorConfig& cfg = DetectorConfig());

  // Adds one calibrated sample (g, dps). Returns true when a hop completed; then read
  // features(), state() and transition().
  bool push(float ax, float ay, float az, float gx, float gy, float gz);

  // User cancel during a pre-alert. Further hot hops are ignored until the motion stops.
  // Returns true if there was a pre-alert to cancel.
  bool cancel();

  const Features& features() const { return f_; }
  State state() const { return state_; }
  Transition transition() const { return tr_; }
  // Hot hops in the current episode (~ seconds of convulsive motion).
  uint16_t evidence() const { return evidence_; }
  // Mean score over the hot hops of the current episode, 0..100 (#EVT conf).
  uint8_t confidence() const;
  uint16_t windowSamples() const { return WINDOW; }
  uint16_t hopSamples() const { return hop_; }
  float fs() const { return fs_; }
  const DetectorConfig& config() const { return cfg_; }

 private:
  void computeFeatures();
  float dominantFrequency(const float* x, const float* y, const float* z, float energy);
  void step();

  DetectorConfig cfg_;
  float fs_ = 52;
  uint16_t hop_ = 52;
  float ax_[WINDOW], ay_[WINDOW], az_[WINDOW];
  float gsq_[WINDOW];  // |w|^2
  uint16_t head_ = 0;
  uint16_t filled_ = 0;
  uint16_t sinceHop_ = 0;

  Features f_;
  State state_ = State::Monitor;
  Transition tr_ = Transition::None;
  uint16_t hotRun_ = 0, coldRun_ = 0, evidence_ = 0, candidateAge_ = 0;
  uint32_t scoreSum_ = 0;
  bool suppressed_ = false;
};

}  // namespace synap
