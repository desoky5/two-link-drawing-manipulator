# Two-Link Drawing Manipulator

A two-link (RR) planar manipulator that draws a **line**, a **circle** and an **infinity shape**.
It combines two courses at E-JUST (Department of Mechatronics and Robotics Engineering):

- **MTE415 Robotics Lab**: kinematics, trajectory planning, velocity control
- **MTE423 Automatic Control II**: state-feedback control of the joints

Hardware: two GA25-370 DC gear motors with quadrature encoders, an ESP32, and 3D-printed links.

## Repository structure

| Folder | Contents |
|---|---|
| `matlab/` | trajectory generation, inverse kinematics, Jacobian, simulation |
| `labview/` | motor model, controller design and simulation (MTE423) |
| `CAD/` | printable parts (STL) and editable solids (STEP), see [`CAD/README.md`](CAD/README.md) |
| `docs/` | flowchart and figures |
| `firmware/` | ESP32 code (in progress) |

## How the program works

1. **Smooth timing**: a cubic time scaling `s(t)` so the pen starts and stops at rest
2. **Path**: pen position and velocity for the chosen shape
3. **Inverse kinematics (IKPM)**: joint angles for every point, with reach and joint-limit checks
4. **Jacobian and IKVM**: joint speeds `w = J \ v`, which are the motor commands
5. **Drift check**: integrates the joint speeds and compares the result with the desired path
6. **Animation** with Peter Corke's Robotics Toolbox

The full flowchart is in [`docs/flowchart.mmd`](docs/flowchart.mmd):

![Program flowchart](docs/flowchart.png)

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

These are design values. They will be replaced by measurements of the built arm.

## Simulation results (T = 8 s)

| Shape | Peak joint 1 speed | Peak joint 2 speed |
|---|---|---|
| Line | 0.23 rad/s | 0.20 rad/s |
| Circle | 0.37 rad/s | 0.56 rad/s |
| Infinity | 0.64 rad/s | 1.19 rad/s |

## Progress

- [x] Trajectory generation for line, circle and infinity
- [x] Inverse kinematics with reach and joint-limit checks
- [x] Jacobian and joint-speed commands
- [x] Mechanical design (CAD)
- [x] Working area (`matlab/working_area.m`)
- [ ] Singularity analysis
- [ ] Drift analysis
- [ ] ESP32 encoder reading and PI speed control
- [ ] Motor model identification
- [ ] State-feedback controller design in LabVIEW (MTE423)
- [ ] Experiments on the real arm

## Author

Omar Desoky ([GitHub](https://github.com/desoky5) · [LinkedIn](https://linkedin.com/in/omardesoky5))
