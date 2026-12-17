// Arduino Mega | Reconstructed ball-and-beam controller.
// The Serial Monitor shows the requested PWM. The driver stays disabled.
const int enablePin = 5;            // L298N ENA, jumper removed
const float target = 0.070f;        // metres
const uint32_t sampleUs = 10000;    // 100 Hz

void setup() {
  digitalWrite(enablePin, LOW);
  pinMode(enablePin, OUTPUT);
  Serial.begin(115200);
}

int motorRequest(float error, float velocity) {
  // Ignore small velocity estimates and stop when the ball is close and slow.
  if (fabsf(velocity) < 0.010f) {
    if (fabsf(error) < 0.018f) return 0;
    velocity = 0;
  }

  // Use gentler gains within 50 mm. The velocity term brakes a fast approach.
  bool nearTarget = fabsf(error) <= 0.050f;
  float kp = nearTarget ? 1.5f : 2.5f;
  float kd = nearTarget ? 4.0f : 5.0f;
  float command = kp * error - kd * velocity;

  if (fabsf(command) < 0.04f) return 0;
  if (command >  0.70f) command =  0.70f;
  if (command < -0.70f) command = -0.70f;
  return int(command * 255);        // Sign gives the direction
}

void loop() {
  static uint32_t lastUs = 0;
  static float filtered = 0, previous = 0;
  static bool first = true;

  uint32_t now = micros();
  uint32_t elapsed = now - lastUs;
  if (elapsed < sampleUs) return;
  lastUs = now;
  if (elapsed > 15000) first = true;  // Skip the derivative after a missed sample

  int raw = analogRead(A0);
  if (raw < 290 || raw > 570) {
    first = true;
    Serial.println("sensor fault");
    return;
  }

  // Convert the filtered IR reading to metres using the measured calibration.
  filtered = first ? raw : (raw + filtered) / 2.0f;
  float position = 0.37478f - 0.0006576f * filtered;
  if (position < 0) position = 0;
  float velocity = first ? 0 : (position - previous) / 0.010f;
  int pwm = first ? 0 : motorRequest(target - position, velocity);
  previous = position;
  first = false;

  Serial.print(position, 5);
  Serial.print(',');
  Serial.print(velocity, 5);
  Serial.print(',');
  Serial.println(pwm);
}
