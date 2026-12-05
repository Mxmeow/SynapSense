#include "SynapLED.h"

namespace SynapLED {
namespace {

// The XIAO RGB LED is common-anode: driving a pin LOW turns that color on.
constexpr uint8_t ON = LOW;
constexpr uint8_t OFF = HIGH;

struct Step {
  bool r, g, b;
  uint16_t ms;
};

// Patterns are cycled forever. Monitor is built at run time because its color depends on the link.
const Step PRE_ALERT[] = {{true, false, false, 250}, {false, false, false, 250}};
const Step ALARM[] = {{true, false, false, 1000}};
const Step FAULT[] = {{true, false, false, 500}, {false, false, true, 500}};

SoftwareTimer timer;
volatile Mode current = Mode::Monitor;
volatile Mode requested = Mode::Monitor;
volatile bool linkUp = false;
uint8_t stepIndex = 0;
volatile uint32_t stepCount = 0;

// Sets the delay to the next step and (re)starts the one-shot timer. Not SoftwareTimer::setPeriod():
// it stops any timer that was inactive when called, and a one-shot timer is inactive inside its own
// callback, so the pattern would freeze on its first step (seen: blue stuck on from boot).
void schedule(uint32_t ms) { xTimerChangePeriod(timer.getHandle(), ms2tick(ms), 0); }

void apply(const Step& s) {
  digitalWrite(LED_RED, s.r ? ON : OFF);
  digitalWrite(LED_GREEN, s.g ? ON : OFF);
  digitalWrite(LED_BLUE, s.b ? ON : OFF);
}

// Runs in the FreeRTOS timer task. It is the only code that advances stepIndex.
void onTimer(TimerHandle_t) {
  if (requested != current) {
    current = requested;
    stepIndex = 0;
  }

  Step monitor[2] = {{false, linkUp, !linkUp, 30}, {false, false, false, 4970}};
  const Step* pattern;
  uint8_t len;
  switch (current) {
    case Mode::PreAlert: pattern = PRE_ALERT; len = 2; break;
    case Mode::Alarm:    pattern = ALARM;     len = 1; break;
    case Mode::Fault:    pattern = FAULT;     len = 2; break;
    default:             pattern = monitor;   len = 2; break;
  }

  if (stepIndex >= len) stepIndex = 0;
  const Step& s = pattern[stepIndex];
  apply(s);
  stepIndex = (stepIndex + 1) % len;
  stepCount = stepCount + 1;
  schedule(s.ms);
}

}  // namespace

void begin() {
  pinMode(LED_RED, OUTPUT);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_BLUE, OUTPUT);

  // L1 boot self-test. Blocking is acceptable here: it runs once before monitoring starts.
  apply({true, false, false, 0});
  delay(150);
  apply({false, true, false, 0});
  delay(150);
  apply({false, false, true, 0});
  delay(150);
  apply({false, false, false, 0});

  timer.begin(10, onTimer, nullptr, false);
  schedule(10);
}

void setMode(Mode m) {
  if (m == requested) return;
  requested = m;
  schedule(1);  // take effect on the next tick instead of after the current step
}

Mode mode() { return requested; }

void setLinkUp(bool connected) { linkUp = connected; }

uint32_t steps() { return stepCount; }

}  // namespace SynapLED
