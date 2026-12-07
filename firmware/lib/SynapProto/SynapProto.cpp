#include "SynapProto.h"

#include <stdarg.h>

namespace SynapProto {

void tag(const char* name, const char* fmt, ...) {
  if (!Serial) return;
  char line[160];
  int n = snprintf(line, sizeof(line), "#%s t=%lu", name, (unsigned long)millis());
  if (fmt != nullptr && n > 0 && n < (int)sizeof(line) - 2) {
    line[n++] = ' ';
    va_list args;
    va_start(args, fmt);
    int m = vsnprintf(line + n, sizeof(line) - n - 1, fmt, args);
    va_end(args);
    if (m > 0) n += min(m, (int)(sizeof(line) - n - 2));
  }
  line[n++] = '\n';
  Serial.write(line, n);
}

// Prints a float with integer arithmetic: scale by 10^decimals, round, then print the whole and
// fractional parts as integers (1.2345 with 3 decimals -> 1235 -> "1" "." "235").
size_t fmtFixed(char* out, size_t len, float value, uint8_t decimals) {
  static const int32_t POW10[] = {1, 10, 100, 1000, 10000};
  if (decimals > 4) decimals = 4;
  int32_t scale = POW10[decimals];
  int32_t scaled = (int32_t)lroundf(value * scale);
  bool neg = scaled < 0;
  uint32_t mag = neg ? (uint32_t)(-scaled) : (uint32_t)scaled;
  int n;
  if (decimals == 0) {
    n = snprintf(out, len, "%s%lu", neg ? "-" : "", (unsigned long)mag);
  } else {
    n = snprintf(out, len, "%s%lu.%0*lu", neg ? "-" : "", (unsigned long)(mag / scale), decimals,
                 (unsigned long)(mag % scale));
  }
  return n > 0 ? (size_t)n : 0;
}

// Collects a sample's Teleplot lines in one buffer and sends them in a single USB write. One
// write per line would cost a USB transfer each, eight times per sample.
void TeleBatch::add(const char* name, uint32_t t_ms, float value, uint8_t decimals) {
  char line[48];
  int n = snprintf(line, sizeof(line), ">%s:%lu:", name, (unsigned long)t_ms);
  if (n <= 0) return;
  n += fmtFixed(line + n, sizeof(line) - n - 1, value, decimals);
  line[n++] = '\n';
  if (n_ + n > sizeof(buf_)) flush();
  memcpy(buf_ + n_, line, n);
  n_ += n;
}

void TeleBatch::flush() {
  if (n_ > 0 && Serial) Serial.write(buf_, n_);
  n_ = 0;
}

int readCommand() {
  while (Serial.available() > 0) {
    int c = Serial.read();
    if (c != '\r' && c != '\n' && c != ' ') return c;
  }
  return -1;
}

}  // namespace SynapProto
