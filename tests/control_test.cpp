// Build from the project root with g++ -std=c++11 tests/control_test.cpp -o test_beam
// Build again with -DBEAM_ENABLE_DRIVE=1 to test the bench path on a mock board.
#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <string>

// Minimal host stand-ins for the Arduino calls used by the real sketch.
constexpr uint8_t A0 = 54, HIGH = 1, LOW = 0;
constexpr int INPUT = 0, OUTPUT = 1, INPUT_PULLUP = 2, RISING = 3;
#define F(x) x
static uint32_t timeUs;
static uint16_t adc;
static int pin[70];
static void (*edge)();
uint32_t micros() { return timeUs; }
void pinMode(int, int) {}
int digitalRead(int p) { return pin[p]; }
void digitalWrite(int p, int v) { pin[p] = v; }
void analogWrite(int p, int v) { pin[p] = v; }
int analogRead(int p) { assert(p == A0); return adc; }
int digitalPinToInterrupt(int p) { return p; }
void attachInterrupt(int p, void (*callback)(), int mode) {
  assert(p == 2 && mode == RISING);
  edge = callback;
}
void noInterrupts() {}
void interrupts() {}
struct MockSerial {
  std::string input;
  void begin(unsigned long baud) { assert(baud == 115200); }
  int available() const { return !input.empty(); }
  int availableForWrite() const { return 63; }
  int read() {
    const int c = input.front();
    input.erase(0, 1);
    return c;
  }
  template <class T> void print(T, int = 0) {}
  template <class T> void println(T) {}
} Serial;

#include "../bench/BallAndBeamBench/BallAndBeamBench.ino"

using beam::Command;
using beam::Status;

static bool closeTo(float actual, float expected) {
  return std::fabs(actual - expected) < 0.00001f;
}

void testLaw() {
  using beam::calibratedPosition;
  using beam::controlLaw;
  using beam::signedDuty;
  assert(closeTo(calibratedPosition(290), 0.184076f));
  assert(closeTo(calibratedPosition(500), 0.04598f));
  assert(calibratedPosition(570) == 0.0f);
  assert(calibratedPosition(0) == 0.18415f);
  // At exactly 50 mm use the near gains, beyond it use the far gains.
  assert(closeTo(controlLaw(0.05f, 0.0f), 0.075f));
  assert(closeTo(controlLaw(-0.06f, 0.02f), -0.25f));
  assert(closeTo(controlLaw(0.04f, -0.02f), 0.14f));
  assert(closeTo(controlLaw(0.04f, 0.009f), 0.06f));
  assert(controlLaw(0.017f, 0.009f) == 0.0f);
  assert(controlLaw(0.02f, 0.0f) == 0.0f); // command below 0.04
  assert(closeTo(controlLaw(0.0f, 0.01f), -0.04f));
  assert(closeTo(controlLaw(0.0f, -0.2f), 0.70f));
  assert(closeTo(controlLaw(0.0f, 0.2f), -0.70f));
  assert(signedDuty(0.04f) == 10 && signedDuty(-0.7f) == -178);
}

void testFeedback() {
  beam::Controller monitor(false);
  const auto seed = monitor.update(500, 0, Command::Arm);
  assert(seed.status == Status::Priming && closeTo(seed.position, 0.04598f));
  const auto step = monitor.update(480, 10000, Command::Arm);
  assert(closeTo(step.position, beam::calibratedPosition(490)));
  assert(closeTo(step.velocity, 0.6576f));
  assert(step.requested == -178 && step.applied == 0 && !monitor.armed());
  const auto next = monitor.update(480, 20000, Command::None);
  assert(closeTo(next.position, beam::calibratedPosition(485)));

  beam::Controller trial(true);
  trial.update(463, 0, Command::None);
  assert(trial.update(463, 10000, Command::Arm).applied == 0);
  assert(trial.update(570, 20000, Command::None).applied == 64);
  const auto reversal = trial.update(290, 30000, Command::None);
  assert(reversal.requested == -178 && reversal.applied == 0);
  assert(trial.update(290, 40000, Command::None).applied == -64);
  assert(trial.update(289, 50000, Command::Arm).status == Status::SensorFault);
  assert(!trial.armed());
  assert(trial.update(571, 60000, Command::None).status == Status::SensorFault);
  assert(trial.update(290, 70000, Command::Arm).status == Status::Priming);
  assert(trial.update(290, 80000, Command::None).applied == 0);
  assert(trial.update(290, 90000, Command::Arm).applied < 0);
  const auto late = trial.update(290, 110000, Command::None);
  assert(late.status == Status::TimingFault && late.applied == 0 && !trial.armed());
}

void testTimeoutAcrossWrap() {
  beam::Controller trial(true);
  uint32_t t = UINT32_MAX - 30000U;
  trial.update(570, t, Command::None);
  for (int i = 0; i < 100; ++i) {
    t += 10000U;
    // Repeated arm commands must not extend an active trial.
    assert(trial.update(570, t, Command::Arm).applied > 0);
  }
  t += 10000U;
  assert(trial.update(570, t, Command::None).applied == 0 && !trial.armed());
}

void tick(uint16_t reading, const char* line = "") {
  adc = reading;
  Serial.input = line;
  timeUs += 10000U;
  loop();
}

void testBoard() {
  setup();
  assert(pin[5] == 0 && pin[22] == LOW && pin[23] == LOW);
  assert(edge && encoderZero == 0);
  pin[3] = HIGH;
  edge();
  assert(encoderCount == 1);
  pin[3] = LOW;
  edge();
  assert(encoderCount == 0);
  tick(570);
  tick(570, "a\r\n");
#if BEAM_ENABLE_DRIVE
  assert(pin[5] == 44 && pin[22] == HIGH && pin[23] == LOW);
#else
  assert(pin[5] == 0 && pin[22] == LOW && pin[23] == LOW);
#endif
  tick(570, "x");
  assert(!controller.armed() && pin[5] == 0);
  tick(290, "a");
#if BEAM_ENABLE_DRIVE
  assert(pin[5] == 64 && pin[22] == LOW && pin[23] == HIGH);
#else
  assert(pin[5] == 0);
#endif
  tick(1023);
  assert(!controller.armed() && pin[5] == 0 && pin[22] == LOW && pin[23] == LOW);
  tick(290);
  tick(290, "ax");
  assert(!controller.armed() && pin[5] == 0);
}

int main() {
  testLaw();
  testFeedback();
  testTimeoutAcrossWrap();
  testBoard();
  std::cout << "Ball-and-beam tests passed (mock drive " << BEAM_ENABLE_DRIVE << ")\n";
}
