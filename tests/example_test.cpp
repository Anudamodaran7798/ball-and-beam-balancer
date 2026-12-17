// Feed the Arduino sketch simulated IR readings and check its Serial output.
#include <cassert>
#include <iomanip>
#include <iostream>
#include <math.h>
#include <sstream>
#include <stdint.h>

constexpr int A0 = 54, OUTPUT = 1, LOW = 0;
uint32_t nowUs;
int adc, enableLevel = -1;
uint32_t micros() { return nowUs; }
int analogRead(int pin) { assert(pin == A0); return adc; }
void pinMode(int pin, int mode) { assert(pin == 5 && mode == OUTPUT); }
void digitalWrite(int pin, int level) {
  assert(pin == 5 && level == LOW);
  enableLevel = level;
}

struct {
  std::ostringstream line;
  void begin(unsigned long baud) { assert(baud == 115200); }
  void print(float value, int digits) {
    line << std::fixed << std::setprecision(digits) << value;
  }
  void print(char c) { line << c; }
  template<class T> void println(T value) { line << value; }
} Serial;

#include "../BallAndBeam/BallAndBeam.ino"

void check(int reading, const char* expected) {
  adc = reading;
  nowUs += 10000;
  Serial.line.str("");
  loop();
  assert(Serial.line.str() == expected);
  assert(enableLevel == LOW);
}

int main() {
  setup();
  assert(enableLevel == LOW);
  check(540, "0.01968,0.00000,0");    // First reading sets the velocity reference.
  check(540, "0.01968,0.00000,32");   // Just over 50 mm from target, high gain.
  check(571, "sensor fault");
  check(400, "0.11174,0.00000,0");    // Start fresh after the fault.
  check(400, "0.11174,0.00000,-15");  // Within 50 mm, low gain.
  check(402, "0.11108,-0.06576,51");  // Filtered ADC = 401. Brake as speed rises.
  check(527, "0.06965,-4.14288,178"); // Fast crossing, command saturates.
  check(464, "0.06965,0.00000,0");    // At rest near target.
  nowUs += 10000;                  // Missed sample, reset velocity estimate.
  check(540, "0.01968,0.00000,0");
  check(289, "sensor fault");
  std::cout << "Ball-and-beam Serial checks passed.\n";
}
