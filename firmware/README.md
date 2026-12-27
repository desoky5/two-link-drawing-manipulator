# Firmware (ESP32, Arduino IDE)

Board: ESP32 DevKit (HW-394, ESP-WROOM-32), Arduino core 3.x, library **ESP32Encoder**.
Wiring: see `docs/report_and_presentation/figs/wiring.pdf`.

| Sketch | Purpose |
|---|---|
| `encoder_raw_test/` | reads the four encoder pins with `digitalRead` and counts edges (wiring check) |
| `encoder_test/` | quadrature counting with the PCNT hardware, prints both counts every 100 ms |
| `motor_ident/` | motor identification: static start duty and step tests at three duties; logs in the same folder |
| `arm_control/` | the controller used for the experiments (below) |

## arm_control

- 10 ms control loop; joint angle from the encoders, calibrated on the mechanical stops
  (shoulder -311.1 counts/rad, elbow -246.9 counts/rad)
- per joint: discrete state feedback with integral action, a 2-state observer
  with Coulomb friction, speed + friction feedforward, back-calculation anti-windup
- PID mode with the same gains for the comparison (command `m`)
- PWM: 20 kHz on IN1-IN4 (drive/brake), ENA/ENB held high
- homing on the clockwise stops, software angle limits, encoder watchdog
- `trajectories.h`: line, circle and infinity as joint angles and speeds (801 points, 10 ms)

Serial Monitor 115200 baud, line ending "Newline":

| Command | Action |
|---|---|
| `h` | home both joints, then go to (90°, 90°) |
| `l` / `c` / `i` | draw line / circle / infinity (moves to the start with the pen up, waits for `g`) |
| `p J DEG` | move joint J to DEG degrees |
| `s J` | +30° step on joint J, prints overshoot, settling time, error |
| `d J` | hold joint J for 4 s (push the link by hand) |
| `m` | toggle state feedback / PID |
| `f` | toggle feedforward |
| `o J DUTY` | 0.5 s open-loop pulse (test) |
| `a` | print the angles and counts |
| `x` | stop the motors |

After each run the ESP32 prints a `RESULT` line and the logged data (CSV).
`arm_control/logs/` holds the recorded runs and `plot.py` to plot them.
