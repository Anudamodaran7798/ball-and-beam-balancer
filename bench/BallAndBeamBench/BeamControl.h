#ifndef BALL_AND_BEAM_CONTROL_H
#define BALL_AND_BEAM_CONTROL_H

#include <math.h>
#include <stdint.h>

// Reconstructed from the project settings. All positions are in metres.
namespace beam {
constexpr uint32_t PERIOD_US = 10000UL;  // 100 Hz
constexpr float DT = 0.01f;
constexpr float ALPHA = 0.50f;
constexpr float X_REF = 0.070f;
constexpr float U_MAX = 0.70f;

// Additional output limits for this reconstruction, separate from PD demand.
constexpr int16_t PWM_CAP = 64;          // 8-bit PWM
constexpr uint32_t ARM_US = 1000000UL; // one brief trial per arm command

inline float calibratedPosition(float raw) {
  const float x = -0.0006576f * raw + 0.37478f;
  if (x < 0.0f) return 0.0f;
  return x > 0.18415f ? 0.18415f : x;
}

inline float controlLaw(float error, float velocity) {
  const bool slow = fabsf(velocity) < 0.01f;
  if (fabsf(error) < 0.018f && slow) return 0.0f;

  const bool far = fabsf(error) > 0.05f;
  const float kp = far ? 2.5f : 1.5f;
  const float kd = far ? 5.0f : 4.0f;
  const float errorRate = slow ? 0.0f : -velocity;  // constant setpoint
  const float u = kp * error + kd * errorRate;
  if (fabsf(u) < 0.04f) return 0.0f;
  if (u > U_MAX) return U_MAX;
  if (u < -U_MAX) return -U_MAX;
  return u;
}

inline int16_t signedDuty(float u) {
  const int16_t duty = static_cast<int16_t>(fabsf(u) * 255.0f);
  return u < 0.0f ? -duty : duty;
}

enum class Command : uint8_t { None, Arm, Stop };
enum class Status : uint8_t { Priming, Ready, SensorFault, TimingFault };

struct Sample {
  Status status;
  float position;
  float velocity;
  int16_t requested; // signed duty before the drive interlock
  int16_t applied;   // signed duty after the drive interlock
};

class Controller {
 public:
  explicit Controller(bool allowDrive) : allowDrive_(allowDrive) {}

  bool armed() const { return armed_; }

  void stop() {
    armed_ = false;
    previousDuty_ = 0;
  }

  Sample update(uint16_t raw, uint32_t nowUs, Command command) {
    // Treat out-of-calibration values as faults rather than end positions.
    if (raw < 290 || raw > 570) return fault(Status::SensorFault);
    const uint32_t dt = nowUs - previousUs_; // unsigned handles micros() wrap
    if (primed_ && (dt < PERIOD_US / 2 || dt > PERIOD_US * 3 / 2)) {
      return fault(Status::TimingFault);
    }
    filteredRaw_ = primed_ ? ALPHA * raw + (1.0f - ALPHA) * filteredRaw_ : raw;
    const float x = calibratedPosition(filteredRaw_);
    // Keep the sketch's nominal 10 ms finite difference.
    const float velocity = primed_ ? (x - previousX_) / DT : 0.0f;
    previousUs_ = nowUs;
    previousX_ = x;
    if (!primed_) {
      primed_ = true;
      return {Status::Priming, x, 0.0f, 0, 0};
    }

    const int16_t requested = signedDuty(controlLaw(X_REF - x, velocity));
    if (command == Command::Stop || (armed_ && nowUs - armStart_ >= ARM_US)) {
      stop();
    } else if (allowDrive_ && !armed_ && command == Command::Arm) {
      armed_ = true;
      armStart_ = nowUs;
    }

    int16_t applied = armed_ ? requested : 0;
    if (applied > PWM_CAP) applied = PWM_CAP;
    if (applied < -PWM_CAP) applied = -PWM_CAP;
    // Require a full idle sample before changing direction.
    if ((applied > 0 && previousDuty_ < 0) || (applied < 0 && previousDuty_ > 0)) {
      applied = 0;
    }
    previousDuty_ = applied;
    return {Status::Ready, x, velocity, requested, applied};
  }

 private:
  Sample fault(Status status) {
    stop();
    primed_ = false;
    return {status, 0.0f, 0.0f, 0, 0};
  }

  const bool allowDrive_;
  bool primed_ = false;
  bool armed_ = false;
  int16_t previousDuty_ = 0;
  uint32_t previousUs_ = 0;
  uint32_t armStart_ = 0;
  float filteredRaw_ = 0.0f;
  float previousX_ = 0.0f;
};
}  // namespace beam

#endif
