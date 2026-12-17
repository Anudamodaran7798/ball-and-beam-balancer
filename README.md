# Ball-and-Beam Balancer

The ball kept overshooting the 70 mm target on our NYU prototype. I calibrated the infrared sensor, connected the Arduino Mega to a linear actuator and tuned two sets of PD gains so the beam made smaller corrections near the target.

[Arduino Mega sketch](BallAndBeam/BallAndBeam.ino) · [Watch the prototype](https://anu-kumarakurup-robotics.mortyyy.chatgpt.site/#project-beam) · [Wiring diagram](electrical-path.png) · [Project brief](https://anu-kumarakurup-robotics.mortyyy.chatgpt.site/files/ball-and-beam-balancer.pdf)

<img src="demo.gif" alt="Pushing the ball off target and watching the controller bring it back" width="360">

*Knocking the ball off target. The controller pulls it back toward the 70 mm setpoint.*

## Braking before the target

Every 10 ms the controller averages the new reading with the previous filtered value. My calibration converts that reading to metres using `x = 0.37478 − 0.0006576 × filteredADC`. The change in position over one sample gives the ball’s velocity.

| Distance from the target | Kp | Kd |
| --- | ---: | ---: |
| 50 mm or less | 1.5 | 4.0 |
| Over 50 mm | 2.5 | 5.0 |

At the target the position error is zero, but a moving ball still needs braking. The velocity term supplies that correction. Inside 18 mm the controller requests a stop when the ball is moving slower than 10 mm/s.

Open [BallAndBeam.ino](BallAndBeam/BallAndBeam.ino) on its own. This sketch reconstructs the loop from our December 2025 project code and notes. At 115200 baud it prints position (m), velocity (m/s) and the signed PWM request. The motor enable stays low.

<details>
<summary>Hardware, bench sketch and tests</summary>

The Sharp sensor feeds A0. The L298N uses D5 for enable with its jumper removed and D22/D23 for direction. The pivot encoder on D2/D3 measures beam angle separately.

![Electrical path from infrared sensor through the Arduino and H-bridge to the actuator](electrical-path.png)

The separate [bench sketch](bench/BallAndBeamBench/BallAndBeamBench.ino) includes the encoder and prints both requested and applied PWM. Drive is disabled by default. The one-second arm window, 64/255 output cap and pause before reversal were added during reconstruction. Verify polarity, calibration, independent travel limits and a power cutoff before any powered test.

Run these tests from the project root with simulated inputs.

```sh
g++ -std=c++11 tests/example_test.cpp -o /tmp/beam-example && /tmp/beam-example
g++ -std=c++11 tests/control_test.cpp -o /tmp/beam-monitor && /tmp/beam-monitor
g++ -std=c++11 -DBEAM_ENABLE_DRIVE=1 tests/control_test.cpp -o /tmp/beam-bench && /tmp/beam-bench
```

[gain_schedule.py](gain_schedule.py) isolates the P and D terms using the [team report’s gains](gains.csv).

</details>
