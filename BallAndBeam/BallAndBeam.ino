// Arduino Mega 2560 | ball-and-beam controller reconstruction
// Default: observe the control calculation with the L298N disabled.
// Verify travel limits, independent power cutoff, polarity and the
// sensor calibration before bench operation. ENA must be driven by D5,
// with the enable jumper removed. Software timing cannot stop a hung MCU.

#include "BeamControl.h"

#ifndef BEAM_ENABLE_DRIVE
#define BEAM_ENABLE_DRIVE 0
#endif
static_assert(BEAM_ENABLE_DRIVE == 0 || BEAM_ENABLE_DRIVE == 1,
              "BEAM_ENABLE_DRIVE must be 0 or 1");

constexpr uint8_t IR_PIN = A0;
constexpr uint8_t ENA = 5;
constexpr uint8_t IN1 = 22;
constexpr uint8_t IN2 = 23;
constexpr int8_t DIRECTION_SIGN = +1;
constexpr uint8_t ENCODER_A = 2;
constexpr uint8_t ENCODER_B = 3;
constexpr int16_t COUNTS_PER_REV = 600;

beam::Controller controller(BEAM_ENABLE_DRIVE == 1);
volatile int16_t encoderCount = 0;
int16_t encoderZero = 0;
uint32_t lastSampleUs = 0;

void encoderEdge() {
  // One A rising edge, B high means positive.
  // The encoder is used only for relative angle telemetry.
  int16_t next = encoderCount + (digitalRead(ENCODER_B) == HIGH ? 1 : -1);
  if (next >= COUNTS_PER_REV || next <= -COUNTS_PER_REV) next = 0;
  encoderCount = next;
}

void disableDriver() {
  analogWrite(ENA, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
}

void applyDuty(int16_t duty) {
#if BEAM_ENABLE_DRIVE
  if (duty != 0 && duty >= -beam::PWM_CAP && duty <= beam::PWM_CAP) {
    const bool forward = DIRECTION_SIGN * duty > 0;
    digitalWrite(IN1, forward ? HIGH : LOW);
    digitalWrite(IN2, forward ? LOW : HIGH);
    analogWrite(ENA, duty > 0 ? duty : -duty);
    return;
  }
#else
  (void)duty;
#endif
  disableDriver();
}

beam::Command readCommand() {
  // Consume at most one serial buffer. A stop overrides any arm request.
  beam::Command command = beam::Command::None;
  for (uint8_t i = 0; i < 64 && Serial.available(); ++i) {
    const int c = Serial.read();
    if (c == '\r' || c == '\n') continue;
    if (c == 'a' && command == beam::Command::None) {
      command = beam::Command::Arm;
    } else {
      command = beam::Command::Stop;  // 'x' or unexpected input
    }
  }
  return command;
}

void reportSample(uint16_t raw, const beam::Sample& sample) {
  // Every tenth tick, skip the line if the serial buffer is busy.
  static uint8_t tick = 0;
  if (++tick < 10 && sample.status == beam::Status::Ready) return;
  tick = 0;
  if (Serial.availableForWrite() < 58) return;
  noInterrupts();
  int16_t count = encoderCount - encoderZero;
  interrupts();
  count %= COUNTS_PER_REV;
  Serial.print(raw);
  Serial.print(',');
  if (sample.status == beam::Status::Ready) {
    Serial.print(sample.position, 5);
    Serial.print(',');
    Serial.print(sample.velocity, 4);
    Serial.print(F(",ready"));
  } else if (sample.status == beam::Status::SensorFault) {
    Serial.print(F(",,,sensor"));
  } else if (sample.status == beam::Status::TimingFault) {
    Serial.print(F(",,,timing"));
  } else {
    Serial.print(F(",,,priming"));
  }
  Serial.print(',');
  Serial.print(count * 360.0f / COUNTS_PER_REV, 1);
  Serial.print(',');
  Serial.print(sample.requested);
  Serial.print(',');
  Serial.print(sample.applied);
  Serial.print(',');
  Serial.println(controller.armed() ? 1 : 0);
}

void setup() {
  pinMode(ENA, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  disableDriver();
  pinMode(IR_PIN, INPUT);
  pinMode(ENCODER_A, INPUT_PULLUP);
  pinMode(ENCODER_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_A), encoderEdge, RISING);
  noInterrupts();
  encoderZero = encoderCount;
  interrupts();
  Serial.begin(115200);
#if BEAM_ENABLE_DRIVE
  Serial.println(F("# Bench mode. a = arm for 1 s, x = stop"));
#else
  Serial.println(F("# Telemetry only. Motor drive disabled."));
#endif
  Serial.println(F("raw,x_m,v_m_s,status,angle_deg,request_pwm,applied_pwm,armed"));
  lastSampleUs = micros();
}

void loop() {
  const uint32_t nowUs = micros();
  if (nowUs - lastSampleUs < beam::PERIOD_US) return;
  lastSampleUs = nowUs;
  const beam::Command command = readCommand();
  const uint16_t raw = analogRead(IR_PIN);  // one reading per tick
  const beam::Sample sample = controller.update(raw, nowUs, command);
  applyDuty(sample.applied);
  reportSample(raw, sample);
}
