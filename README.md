# Two-Link Drawing Manipulator

A two-link (RR) planar manipulator that draws a **line**, a **circle** and an **infinity shape**.
It combines two courses at E-JUST (Department of Mechatronics and Robotics Engineering):

- **MTE415 Robotics Lab**: kinematics, trajectory planning, velocity control
- **MTE423 Automatic Control II**: state-feedback control of the joints

Hardware: two GA25-370 DC gear motors with quadrature encoders, an L298N driver, an ESP32, a 12 V battery and 3D-printed links.

![The arm](docs/report_and_presentation/figs/photo_arm.jpg)

## Repository structure

| Folder | Contents |
|---|---|
| `matlab/` | trajectory generation, inverse kinematics, Jacobian, simulation |
| `labview/` | motor model, controller design and simulation (MTE423) |
| `CAD/` | printable parts (STL) and editable solids (STEP), see [`CAD/README.md`](CAD/README.md) |
| `docs/report_and_presentation/` | LaTeX report and presentation, figures, wiring diagram |
| `firmware/` | ESP32 code: encoder tests, motor identification, joint control and trajectory playback, see [`firmware/README.md`](firmware/README.md) |

## How the program works

1. **Smooth timing**: a cubic time scaling `s(t)` so the pen starts and stops at rest
2. **Path**: pen position and velocity for the chosen shape
3. **Inverse kinematics (IKPM)**: joint angles for every point, with reach and joint-limit checks
4. **Jacobian and IKVM**: joint speeds `w = J \ v`, which are the motor commands
5. **Drift check**: integrates the joint speeds and compares the result with the desired path
6. **Animation** with Peter Corke's Robotics Toolbox

The full flowchart is in [`docs/report_and_presentation/flowchart.mmd`](docs/report_and_presentation/flowchart.mmd):

![Program flowchart](docs/report_and_presentation/flowchart.png)

## Running the simulation

Requirements: MATLAB and [Peter Corke's Robotics Toolbox](https://github.com/petercorke/robotics-toolbox-matlab).

```matlab
startup_rvc                 % load the toolbox
cd matlab
two_link_manipulator        % set shape = 'line', 'circle' or 'infinity' at the top
working_area                % working area and its size
```

## Arm parameters (design values)

| Parameter | Value |
|---|---|
| Link 1 length `l1` | 10 cm |
| Link 2 length `l2` | 7.5 cm (for a 10 mm pen) |
| Joint 1 range | 0° to 180° |
| Joint 2 range | 15° to 150° |
| Working area | 431.6 cm² |

Mechanical stops on the built arm: joint 1 at -5° and 185°, joint 2 at 10° and 152.5° (used for calibration and homing).

## Simulation results (T = 8 s)

| Shape | Peak joint 1 speed | Peak joint 2 speed |
|---|---|---|
| Line | 0.23 rad/s | 0.20 rad/s |
| Circle | 0.37 rad/s | 0.56 rad/s |
| Infinity | 0.64 rad/s | 1.19 rad/s |

## Experimental results (state feedback, T = 8 s)

Pen error computed from the encoder angles with the direct kinematics:

| Shape | Runs | Pen error RMS | Pen error max |
|---|---|---|---|
| Line | 1 | 1.18 mm | 2.83 mm |
| Circle | 3 | 1.03 mm | 2.98-3.46 mm |
| Infinity | 4 | 1.10 mm | 2.71-3.85 mm |

### PID vs state feedback (same gains)

| Test | State feedback | PID |
|---|---|---|
| Circle, pen error RMS | 1.08 mm (11 runs) | 0.68 mm (4 runs) |
| Circle, pen error max | 2.63-4.66 mm | 2.01-2.76 mm |
| 30° step, shoulder (overshoot, 2 % settling) | 8.8 %, 0.42 s | 2.6 %, 0.32 s |
| 30° step, elbow (overshoot, 2 % settling) | 14.5 %, 0.14 s | 8.3 %, 0.27 s |

Steady-state error is below one encoder count (0.18° shoulder, 0.23° elbow) in every step.
Clamping the integrator to |e| < 5° cut the state-feedback step overshoot from 31-35 % to 9-15 %.
On the hardware the PID wins because it damps with the measured speed, while the observer's speed estimate lags at stick-slip transitions.

### Feedforward on/off (circle, state feedback, pen up)

| | Pen error RMS | Pen error max |
|---|---|---|
| With speed + friction feedforward | 1.15 mm | 2.72 mm |
| Without feedforward | 1.45 mm | 3.83 mm |

Identified joint models (duty input, `w' = -w/tau + K/tau (u - d0 sign w)`):
shoulder K = 15.3 rad/s, tau = 31 ms, d0 = 0.18; elbow K = 24.9 rad/s, tau = 32 ms, d0 = 0.15.

## Progress

- [x] Trajectory generation for line, circle and infinity
- [x] Inverse kinematics with reach and joint-limit checks
- [x] Jacobian and joint-speed commands
- [x] Mechanical design (CAD)
- [x] Working area (`matlab/working_area.m`)
- [x] Singularity and drift analysis
- [x] State-feedback controller design in LabVIEW (MTE423): model, PID, servo, observer, anti-windup, tracking
- [x] ESP32 encoder reading and calibration on the mechanical stops
- [x] Motor model identification
- [x] Discrete state-feedback control with observer on the ESP32
- [x] Drawing line, circle and infinity on the real arm
- [x] PID vs state feedback on the hardware, step responses, feedforward on/off
- [x] LabVIEW animation (`labview/joint_animation.vi`)
- [x] Report and presentation (`docs/report_and_presentation/`)

## Author

Omar Desoky ([GitHub](https://github.com/desoky5) · [LinkedIn](https://linkedin.com/in/omardesoky5))
