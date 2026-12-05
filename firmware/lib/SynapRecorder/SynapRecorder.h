// SynapRecorder - the on-device data window (REQUIREMENTS.md A8, A9).
//
// Keeps the last SECONDS of raw IMU samples in a ring buffer. snapshot() freezes a copy
// at an event; startDump()/serviceDump() send that copy over USB a few lines per call so
// a dump never blocks acquisition long enough to drop samples.
#pragma once
#include <Arduino.h>
#include <SynapIMU.h>

class SynapRecorder {
 public:
  static constexpr uint16_t SECONDS = 10;
  static constexpr uint16_t MAX_FS = 104;
  static constexpr uint16_t CAPACITY = SECONDS * MAX_FS;

  void begin(uint16_t fs);
  void push(const SynapIMU::Sample& s);

  // Copies the newest SECONDS*fs samples (or all, if fewer) and tags them with id.
  void snapshot(uint16_t id);

  // Starts a dump of the last snapshot; takes a live snapshot with id 0 if none exists.
  void startDump();
  // Prints up to maxLines dump lines. Call once per loop iteration.
  void serviceDump(uint8_t maxLines);
  bool dumping() const { return dumpIndex_ >= 0; }

  uint16_t windowSamples() const { return fs_ * SECONDS; }
  // Copies the newest n samples, oldest first. Returns how many were copied.
  uint16_t latest(SynapIMU::Sample* out, uint16_t n) const;

 private:
  SynapIMU::Sample ring_[CAPACITY];
  SynapIMU::Sample snap_[CAPACITY];
  uint16_t fs_ = 52;
  uint16_t head_ = 0;   // next write position
  uint16_t count_ = 0;  // valid samples in ring_
  uint16_t snapCount_ = 0;
  uint16_t snapId_ = 0;
  bool haveSnap_ = false;
  int32_t dumpIndex_ = -1;
};
