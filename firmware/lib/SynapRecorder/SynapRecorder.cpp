#include "SynapRecorder.h"

#include <SynapProto.h>

void SynapRecorder::begin(uint16_t fs) {
  fs_ = min(fs, MAX_FS);
  head_ = 0;
  count_ = 0;
  haveSnap_ = false;
  dumpIndex_ = -1;
}

// Ring buffer: always holds the most recent CAPACITY samples (about 19 s), overwriting the
// oldest. snapshot() copies the last 10 s into a second buffer, so the motion that led to an
// event is frozen even though the ring keeps filling (A8, A9).
void SynapRecorder::push(const SynapIMU::Sample& s) {
  ring_[head_] = s;
  head_ = (head_ + 1) % CAPACITY;
  if (count_ < CAPACITY) count_++;
}

uint16_t SynapRecorder::latest(SynapIMU::Sample* out, uint16_t n) const {
  if (n > count_) n = count_;
  uint16_t start = (head_ + CAPACITY - n) % CAPACITY;
  for (uint16_t i = 0; i < n; i++) out[i] = ring_[(start + i) % CAPACITY];
  return n;
}

void SynapRecorder::snapshot(uint16_t id) {
  snapCount_ = latest(snap_, windowSamples());
  snapId_ = id;
  haveSnap_ = true;
}

void SynapRecorder::startDump() {
  if (!haveSnap_) snapshot(0);
  dumpIndex_ = 0;
  SynapProto::tag("DUMP", "id=%u n=%u fs=%u", snapId_, snapCount_, fs_);
}

// Sends a few rows per loop pass instead of the whole dump at once. Printing ~540 rows in one
// go would block the loop for longer than a sample period and drop IMU samples; this way
// sampling and detection keep running during a dump.
void SynapRecorder::serviceDump(uint8_t maxLines) {
  if (dumpIndex_ < 0 || !Serial) return;
  char line[80];
  for (uint8_t k = 0; k < maxLines && dumpIndex_ < snapCount_; k++, dumpIndex_++) {
    const SynapIMU::Sample& s = snap_[dumpIndex_];
    size_t n = 0;
    for (int i = 0; i < 3; i++) {
      n += SynapProto::fmtFixed(line + n, sizeof(line) - n, SynapIMU::accelG(s.a[i]), 3);
      line[n++] = ',';
    }
    for (int i = 0; i < 3; i++) {
      n += SynapProto::fmtFixed(line + n, sizeof(line) - n, SynapIMU::gyroDps(s.g[i], i), 1);
      line[n++] = i < 2 ? ',' : '\n';
    }
    Serial.write(line, n);
  }
  if (dumpIndex_ >= snapCount_) {
    SynapProto::tag("END", "id=%u", snapId_);
    dumpIndex_ = -1;
  }
}
