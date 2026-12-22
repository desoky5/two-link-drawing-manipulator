# CAD files

All parts use M5 screws, except the four M3 countersunk screws that hold the motors.

## Parts to print

| Part | STL | STEP |
|---|---|---|
| Base | `5mm/STL/base_M5_v2.stl` | `5mm/solid_parts/v2/base_M5_v2.step` |
| Top plate | `5mm/STL/v3/top_plate_M5_v3.stl` | `5mm/solid_parts/v3/top_plate_M5_v3.step` |
| Link 1 | `5mm/STL/v3/link1_M5_v3.stl` | `5mm/solid_parts/v3/link1_M5_v3.step` |
| Link 2 | `5mm/STL/v3/link2_M5_v3.stl` | `5mm/solid_parts/v3/link2_M5_v3.step` |
| Fit test (print first) | `5mm/STL/v3/fit_test_hub_v3.stl` | |

The full assembly is `5mm/solid_parts/v3/assembly_M5_v3.step`.

## Print settings

PLA or PETG, 0.2 mm layers, 4 walls, 30% infill, no supports, parts printed as oriented in the files.

## Hardware

| Item | Quantity | Use |
|---|---|---|
| M5x10 | 2 | lock the links to the motor shafts |
| M5x16 | 5 | top plate to base (4), pen clamp (1) |
| M5x20 | 2 | joint 1 mechanical stops |
| M5x25 | 3 | base to the board |
| M5 hex nut (8 mm AF) | 8 | |
| M3x8 countersunk | 4 | motors |
| 608ZZ bearing | 1 | under link 1 |

## Design values

- Joint 1 to joint 2: 100 mm
- Joint 2 to pen: 75 mm for a 10 mm pen
- Mechanical stops: joint 1 at about -5 and 185 deg, joint 2 at about 10 and 152 deg
