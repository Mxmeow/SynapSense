// SynapProto - the USB serial line protocol (Teleplot telemetry and #TAG status lines).
//
//   >name:<t_ms>:<value>      Teleplot telemetry with device timestamp
//   #TAG t=<t_ms> k=v ...     machine-readable status and events
//
// Only the Arduino loop task may print, so lines from different tasks never interleave.
// Values are formatted with integer math: no dependency on printf float support.
#pragma once
#include <Arduino.h>

namespace SynapProto {

// Prints "#NAME t=<millis>" followed by " " + the formatted text (if any) and a newline.
void tag(const char* name, const char* fmt = nullptr, ...) __attribute__((format(printf, 2, 3)));

// Formats value (a float) with the given decimals into out. Returns characters written.
size_t fmtFixed(char* out, size_t len, float value, uint8_t decimals);

// Accumulates telemetry lines and writes them with a single Serial.write.
class TeleBatch {
 public:
  void add(const char* name, uint32_t t_ms, float value, uint8_t decimals);
  void flush();

 private:
  char buf_[512];
  size_t n_ = 0;
};

// Returns the next command byte from USB serial, skipping CR, LF and spaces; -1 if none.
int readCommand();

}  // namespace SynapProto
