# Ball-and-Beam Balancer

I used position feedback to correct a rolling ball by varying the angle of a motorized beam.

**PD example + wiring diagram** · Python · CSV + PNG

[Project gallery](https://anu-kumarakurup-robotics.mortyyy.chatgpt.site/#project-beam) · [Project brief (PDF)](https://anu-kumarakurup-robotics.mortyyy.chatgpt.site/files/ball-and-beam-balancer.pdf)

<img src="preview.jpg" width="640" alt="Physical prototype">

A linear actuator tilts one end of a printed beam. The Arduino Mega estimates ball position from an infrared sensor, compares it to the target, and commands the motor driver. The physical project also used a rotary encoder at the pivot.

My role on the team was integrating the controller with the physical hardware. The team used larger proportional and derivative gains for recovery far from the target and lower gains near it to reduce overshoot.

## Try the reported gains

Keep `gain_schedule.py` and `gains.csv` together and run `python3 gain_schedule.py` with Python 3.9 or later. The script evaluates this control law for a sequence of synthetic samples.

`command = Kp × position error + Kd × rate of change of error`

The CSV contains both gain pairs from the controller design section of the team’s *Planar Rotating Platform* report (NYU, December 2025). The standalone Python example is a reconstruction. The report did not specify the switching threshold, so the example uses a configurable boundary of 0.02 in the same arbitrary units as the sample errors. The output is an unscaled control value. Hardware commands and measured responses are outside this example.

Compare the two terms in the third sample. With error 0.01 and error rate −0.01, the derivative term outweighs the proportional term. The controller can request braking before the ball reaches the target.

## Electrical integration

The team report documents the sensor, controller, driver and actuator connections.

![Electrical integration diagram](electrical-path.png)
