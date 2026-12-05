// SynapDetect - generalized tonic-clonic (GTC) seizure detector (REQUIREMENTS.md section 4).
//
// Pure C++ with no Arduino dependency: the same code runs on the XIAO and in the host unit
// tests (pio test -e native). Feed it calibrated samples; it reports features once per hop and
// state transitions.
//
// Target signature: the clonic phase of a GTC seizure, i.e. sustained, rhythmic, high-amplitude
// jerking of the arm. A hop is "hot" only if ALL of these hold (multi-feature, D3):
//   - intensity: RMS of dynamic acceleration over the last hop    >= accelOn
//   - rotation:  RMS of angular rate over the last hop             >= gyroOn
//   - rhythm:    peak of the 3-axis autocorrelation of the window   >= rhythmOn
//                at a lag inside the clonic band fLow..fHigh
// Persistence turns hot hops into states:
//   MONITOR --preHops consecutive hot--> CANDIDATE (#PRE, pre-alert)
//   CANDIDATE --confirmHops hot in total--> ALARM (#EVT)        or --cold--> MONITOR (#CAN)
//   ALARM --clearHops consecutive cold--> COOLDOWN (#CLR)
//   COOLDOWN --preHops hot--> ALARM again, same event (one event per episode, D5)
//   COOLDOWN --cooldownHops cold--> MONITOR
// "Cold" uses a lower intensity threshold (accelOff) than "hot": hysteresis (D4).
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace synap {

// Every tunable number of the detector, in one place (D4). Tune with the scenario runs.
struct DetectorConfig {
  float fLow = 2.5f;          // Hz, slowest jerking counted (jogging arm swing measured ~2.3 Hz)
  float fHigh = 8.0f;         // Hz, fastest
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
  float energy = 0;    // variance of |a| over the window, g^2
  float p2p = 0;       // peak-to-peak |a| over the window, g
  float domf = 0;      // dominant rhythm frequency, Hz (0 if none in band)
  float rhythm = 0;    // autocorrelation peak in the clonic band, 0..1
  float accelRms = 0;  // dynamic acceleration RMS over the last hop, g
  float gyroRms = 0;   // angular rate RMS over the last hop, dps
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

  // User cancel during a pre-alert (D7). Further hot hops are ignored until the motion stops.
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
