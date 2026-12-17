# Ball-and-Beam Balancer

On our NYU prototype the ball kept overshooting the 70 mm target. I integrated the position sensor, Arduino Mega and linear actuator, then tuned two sets of PD gains so the beam would make smaller corrections near the target.

[Arduino Mega sketch](BallAndBeam/BallAndBeam.ino) · [Control law](BallAndBeam/BeamControl.h) · [Watch the prototype](https://anu-kumarakurup-robotics.mortyyy.chatgpt.site/#project-beam) · [Project brief](https://anu-kumarakurup-robotics.mortyyy.chatgpt.site/files/ball-and-beam-balancer.pdf)

<img src="preview.jpg" alt="Orange ball on the pivoting beam during a bench test" width="420">

## When the gains change

Every 10 ms the controller blends the latest infrared reading with the previous filtered value in equal parts. I calibrated the sensor with `x = 0.37478 − 0.0006576 × filteredADC` in meters. The controller estimates velocity from consecutive positions. The pivot encoder records angle separately.

| Absolute distance from the target | Kp | Kd |
| --- | ---: | ---: |
| 50 mm or less | 1.5 | 4.0 |
| Over 50 mm | 2.5 | 5.0 |

At 40 mm from the target the controller uses the lower gains. If the ball is still moving fast as it crosses the target, the velocity term can request braking. The controller stops inside 18 mm when speed is below 10 mm/s. It also suppresses commands smaller than 0.04 in magnitude and limits demand to ±0.70.

## Read the serial trace

Open `BallAndBeam/BallAndBeam.ino` with its header alongside it. The sketch reconstructs the December 2025 controller from the project code and notes. The Sharp sensor uses A0, the L298N uses D5 for PWM and D22/D23 for direction, and the encoder uses D2/D3.

At 115200 baud compare `request_pwm` with `applied_pwm`. **Drive is disabled by default.** The optional bench mode adds a one-second arm window, a 64/255 output cap and an idle cycle before reversal. Those checks are new. Verify polarity, calibration, independent travel limits and a power cutoff before any powered test.

![Electrical path from infrared sensor through the Arduino and H-bridge to the actuator](electrical-path.png)

## Run the tests without hardware

```sh
g++ -std=c++11 tests/control_test.cpp -o /tmp/beam-monitor && /tmp/beam-monitor
g++ -std=c++11 -DBEAM_ENABLE_DRIVE=1 tests/control_test.cpp -o /tmp/beam-bench && /tmp/beam-bench
```

The [tests](tests/control_test.cpp) exercise the sketch with simulated inputs. [gain_schedule.py](gain_schedule.py) isolates the P and D terms using the [team report’s gains](gains.csv).
