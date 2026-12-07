#include "SynapDetect.h"

#include <arduinoFFT.h>

#include <math.h>

namespace synap {
namespace {

float clamp01(float v) { return v < 0 ? 0 : (v > 1 ? 1 : v); }

}  // namespace

void Detector::begin(float fs, const DetectorConfig& cfg) {
  cfg_ = cfg;
  fs_ = fs;
  long hop = lroundf(fs);
  hop_ = (uint16_t)(hop < 1 ? 1 : (hop > MAX_HOP ? MAX_HOP : hop));
  head_ = filled_ = sinceHop_ = 0;
  f_ = Features();
  state_ = State::Monitor;
  tr_ = Transition::None;
  hotRun_ = coldRun_ = evidence_ = candidateAge_ = 0;
  scoreSum_ = 0;
  suppressed_ = false;
}

bool Detector::push(float ax, float ay, float az, float gx, float gy, float gz) {
  ax_[head_] = ax;
  ay_[head_] = ay;
  az_[head_] = az;
  gsq_[head_] = gx * gx + gy * gy + gz * gz;
  head_ = (uint16_t)((head_ + 1) % WINDOW);
  if (filled_ < WINDOW) filled_++;
  if (++sinceHop_ < hop_) return false;
  sinceHop_ = 0;
  if (filled_ == WINDOW) {
    computeFeatures();
  } else {
    f_ = Features();  // warming up: neither hot nor cold
  }
  step();
  return true;
}

// Dominant frequency of the detrended 3-axis window with arduinoFFT (course quick-start guide,
// FFT 2): Hann window, forward FFT per axis, power re^2 + im^2 summed over the axes. The sum is
// the squared Euclidean norm of the 3-D spectrum, so a rhythm counts the same whichever way the
// wrist points. Peak search over domfSearchLo..domfSearchHi with parabolic interpolation between
// bins (resolution fs/N = 0.21 Hz at 54 Hz).
float Detector::dominantFrequency(const float* x, const float* y, const float* z, float energy) {
  const uint16_t N = WINDOW;
  static float re[WINDOW], im[WINDOW], power[WINDOW / 2 + 1];
  static ArduinoFFT<float> fft(re, im, WINDOW, 1.0f, true);  // true: cache the window factors
  if (energy < 1e-6f) return 0;
  const float* axes[3] = {x, y, z};
  for (uint16_t k = 0; k <= N / 2; k++) power[k] = 0;
  for (const float* v : axes) {
    for (uint16_t i = 0; i < N; i++) {
      re[i] = v[i];
      im[i] = 0;
    }
    fft.windowing(FFTWindow::Hann, FFTDirection::Forward);
    fft.compute(FFTDirection::Forward);
    // Power directly: complexToMagnitude() would take a square root we would undo.
    for (uint16_t k = 0; k <= N / 2; k++) power[k] += re[k] * re[k] + im[k] * im[k];
  }
  const float bin = fs_ / N;
  int lo = (int)ceilf(cfg_.domfSearchLo / bin), hi = (int)floorf(cfg_.domfSearchHi / bin);
  if (lo < 1) lo = 1;
  if (hi > N / 2 - 1) hi = N / 2 - 1;
  if (hi < lo) return 0;
  int best = lo;
  for (int k = lo + 1; k <= hi; k++)
    if (power[k] > power[best]) best = k;
  float a = power[best - 1], b = power[best], c = power[best + 1];
  float denom = a - 2 * b + c;
  float d = denom < 0 ? 0.5f * (a - c) / denom : 0;
  return ((float)best + d) * bin;
}

void Detector::computeFeatures() {
  const uint16_t N = WINDOW;
  // Scratch buffers, chronological order. Static so the loop task's stack stays small.
  static float dx[WINDOW], dy[WINDOW], dz[WINDOW], e[WINDOW];

  float sx = 0, sy = 0, sz = 0;
  for (uint16_t i = 0; i < N; i++) {
    uint16_t k = (uint16_t)((head_ + i) % N);
    dx[i] = ax_[k];
    dy[i] = ay_[k];
    dz[i] = az_[k];
    sx += dx[i];
    sy += dy[i];
    sz += dz[i];
  }

  // Last hop: intensity about the hop's own mean (removes gravity), rotation, and jerk.
  const uint16_t h = hop_ < N ? hop_ : N;
  float hx = 0, hy = 0, hz = 0, gs = 0, js = 0;
  for (uint16_t i = N - h; i < N; i++) {
    hx += dx[i];
    hy += dy[i];
    hz += dz[i];
    gs += gsq_[(head_ + i) % N];
    if (i > N - h) {
      float a = dx[i] - dx[i - 1], b = dy[i] - dy[i - 1], c = dz[i] - dz[i - 1];
      js += a * a + b * b + c * c;
    }
  }
  f_.jerk = h > 1 ? fs_ * sqrtf(js / (h - 1)) : 0;
  hx /= h;
  hy /= h;
  hz /= h;
  float hs = 0;
  for (uint16_t i = N - h; i < N; i++) {
    float a = dx[i] - hx, b = dy[i] - hy, c = dz[i] - hz;
    hs += a * a + b * b + c * c;
  }
  f_.accelRms = sqrtf(hs / h);
  f_.gyroRms = sqrtf(gs / h);

  // Rhythm: normalised autocorrelation of the detrended 3-axis acceleration over the window.
  // Using the vector (not |a|) keeps the true jerk frequency; |a| would double it.
  float mx = sx / N, my = sy / N, mz = sz / N, total = 0, emax = 0;
  for (uint16_t i = 0; i < N; i++) {
    dx[i] -= mx;
    dy[i] -= my;
    dz[i] -= mz;
    e[i] = dx[i] * dx[i] + dy[i] * dy[i] + dz[i] * dz[i];  // squared Euclidean distance from the mean
    total += e[i];
    if (e[i] > emax) emax = e[i];
  }
  f_.energy = total / N;
  f_.p2p = 2 * sqrtf(emax);
  f_.rhythm = 0;
  f_.rhythmf = 0;
  f_.domf = dominantFrequency(dx, dy, dz, total);
  int lmin = (int)floorf(fs_ / cfg_.fHigh);
  int lmax = (int)ceilf(fs_ / cfg_.fLow);
  if (lmin < 2) lmin = 2;
  if (lmax > N / 2) lmax = N / 2;
  if (total > 1e-6f && lmax > lmin) {
    static float r[WINDOW / 2 + 2];
    float head = total, tail = total;  // energy of t < N-L and of t >= L
    for (int L = 1; L <= lmax + 1; L++) {
      head -= e[N - L];
      tail -= e[L - 1];
      if (L < lmin - 1) continue;
      float num = 0;
      for (int t = 0; t < N - L; t++) num += dx[t] * dx[t + L] + dy[t] * dy[t + L] + dz[t] * dz[t + L];
      float den = sqrtf(head * tail);
      r[L] = den > 1e-9f ? num / den : 0;
    }
    // Strongest interior local maximum, then the shortest lag within 90 % of it, so a
    // multiple of the true period is never preferred over the period itself.
    float best = 0;
    for (int L = lmin; L <= lmax; L++) {
      if (r[L] >= r[L - 1] && r[L] >= r[L + 1] && r[L] > best) best = r[L];
    }
    if (best > 0) {
      for (int L = lmin; L <= lmax; L++) {
        if (r[L] >= r[L - 1] && r[L] >= r[L + 1] && r[L] >= 0.9f * best) {
          float denom = r[L - 1] - 2 * r[L] + r[L + 1];
          float d = denom < 0 ? 0.5f * (r[L - 1] - r[L + 1]) / denom : 0;
          f_.rhythm = clamp01(r[L]);
          f_.rhythmf = fs_ / ((float)L + d);
          break;
        }
      }
    }
  }

  float c = clamp01(f_.accelRms / (2 * cfg_.accelOn)) + clamp01(f_.gyroRms / (2 * cfg_.gyroOn)) +
            clamp01(f_.rhythm / (2 * cfg_.rhythmOn));
  f_.score = (uint8_t)lroundf(100 * c / 3);
  // domf is reported, not gated: a seizure with large slow limb movement can put the strongest
  // spectral peak below the band while its jerks still form a clear in-band rhythm.
  // rhythmf trims the lag search's rounding at the band edges (lag 22 = 2.46 Hz at 54 Hz).
  f_.hot = f_.accelRms >= cfg_.accelOn && f_.gyroRms >= cfg_.gyroOn && f_.rhythm >= cfg_.rhythmOn &&
           f_.rhythmf >= cfg_.fLow && f_.rhythmf <= cfg_.fHigh;
  f_.cold = f_.accelRms < cfg_.accelOff;
}

void Detector::step() {
  tr_ = Transition::None;
  bool hot = f_.hot;
  if (hot) {
    hotRun_++;
    coldRun_ = 0;
  } else {
    hotRun_ = 0;
    coldRun_ = f_.cold ? (uint16_t)(coldRun_ + 1) : 0;
  }
  if (suppressed_) {
    if (coldRun_ >= cfg_.cancelColdHops) suppressed_ = false;
    hot = false;  // a cancelled episode must not re-trigger while it continues
    hotRun_ = 0;
  }

  switch (state_) {
    case State::Monitor:
      if (hot) {
        scoreSum_ = hotRun_ == 1 ? f_.score : scoreSum_ + f_.score;
      }
      if (hotRun_ >= cfg_.preHops) {
        state_ = State::Candidate;
        tr_ = Transition::PreAlert;
        evidence_ = hotRun_;
        candidateAge_ = 0;
      }
      break;

    case State::Candidate:
      candidateAge_++;
      if (hot) {
        evidence_++;
        scoreSum_ += f_.score;
      }
      if (evidence_ >= cfg_.confirmHops) {
        state_ = State::Alarm;
        tr_ = Transition::Confirmed;
      } else if (coldRun_ >= cfg_.cancelColdHops || candidateAge_ >= cfg_.candidateMaxHops) {
        state_ = State::Monitor;
        tr_ = Transition::Cancelled;
        evidence_ = 0;
      }
      break;

    case State::Alarm:
      if (hot) {
        evidence_++;
        scoreSum_ += f_.score;
      }
      if (coldRun_ >= cfg_.clearHops) {
        state_ = State::Cooldown;
        tr_ = Transition::Cleared;
      }
      break;

    case State::Cooldown:
      if (hot) {
        evidence_++;
        scoreSum_ += f_.score;
      }
      if (hotRun_ >= cfg_.preHops) {
        state_ = State::Alarm;
        tr_ = Transition::Resumed;
      } else if (coldRun_ >= cfg_.cooldownHops) {
        state_ = State::Monitor;
        tr_ = Transition::Rearmed;
        evidence_ = 0;
        scoreSum_ = 0;
      }
      break;
  }
}

bool Detector::cancel() {
  if (state_ != State::Candidate) return false;
  state_ = State::Monitor;
  tr_ = Transition::Cancelled;
  evidence_ = 0;
  hotRun_ = 0;
  suppressed_ = true;
  return true;
}

uint8_t Detector::confidence() const {
  if (evidence_ == 0) return 0;
  uint32_t c = scoreSum_ / evidence_;
  return (uint8_t)(c > 100 ? 100 : c);
}

}  // namespace synap
