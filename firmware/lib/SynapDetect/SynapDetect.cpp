#include "SynapDetect.h"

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

void Detector::computeFeatures() {
  const uint16_t N = WINDOW;
  // Scratch buffers, chronological order. Static so the loop task's stack stays small.
  static float dx[WINDOW], dy[WINDOW], dz[WINDOW], e[WINDOW];

  float sx = 0, sy = 0, sz = 0, smag = 0, smag2 = 0, mmin = 1e9f, mmax = -1e9f;
  for (uint16_t i = 0; i < N; i++) {
    uint16_t k = (uint16_t)((head_ + i) % N);
    dx[i] = ax_[k];
    dy[i] = ay_[k];
    dz[i] = az_[k];
    sx += dx[i];
    sy += dy[i];
    sz += dz[i];
    float m = sqrtf(dx[i] * dx[i] + dy[i] * dy[i] + dz[i] * dz[i]);
    smag += m;
    smag2 += m * m;
    if (m < mmin) mmin = m;
    if (m > mmax) mmax = m;
  }
  float mean = smag / N;
  f_.energy = smag2 / N - mean * mean;
  if (f_.energy < 0) f_.energy = 0;
  f_.p2p = mmax - mmin;

  // Last hop: intensity about the hop's own mean (removes gravity), and rotation.
  const uint16_t h = hop_ < N ? hop_ : N;
  float hx = 0, hy = 0, hz = 0, gs = 0;
  for (uint16_t i = N - h; i < N; i++) {
    hx += dx[i];
    hy += dy[i];
    hz += dz[i];
    gs += gsq_[(head_ + i) % N];
  }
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
  float mx = sx / N, my = sy / N, mz = sz / N, total = 0;
  for (uint16_t i = 0; i < N; i++) {
    dx[i] -= mx;
    dy[i] -= my;
    dz[i] -= mz;
    e[i] = dx[i] * dx[i] + dy[i] * dy[i] + dz[i] * dz[i];
    total += e[i];
  }
  f_.rhythm = 0;
  f_.domf = 0;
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
          f_.domf = fs_ / ((float)L + d);
          break;
        }
      }
    }
  }

  float c = clamp01(f_.accelRms / (2 * cfg_.accelOn)) + clamp01(f_.gyroRms / (2 * cfg_.gyroOn)) +
            clamp01(f_.rhythm / (2 * cfg_.rhythmOn));
  f_.score = (uint8_t)lroundf(100 * c / 3);
  f_.hot = f_.accelRms >= cfg_.accelOn && f_.gyroRms >= cfg_.gyroOn && f_.rhythm >= cfg_.rhythmOn &&
           f_.domf >= cfg_.fLow && f_.domf <= cfg_.fHigh;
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
