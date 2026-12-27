<div align="center">

# VEX V5RC High Stakes · Team 19359A

**Competition robot code for the 2024–2025 VEX V5 Robotics Competition season: a 6-motor LemLib drivetrain, tracking-wheel odometry, PID-controlled Lady Brown, colour-sorting intake, and a nine-part programming skills autonomous.**

![C++](https://img.shields.io/badge/C%2B%2B-PROS-00599C?logo=cplusplus&logoColor=white)
![PROS](https://img.shields.io/badge/PROS-kernel%204.1.1-6C3FC5)
![LemLib](https://img.shields.io/badge/LemLib-0.5.5-FF6B35)
![VEX](https://img.shields.io/badge/VEX%20V5RC-High%20Stakes%202024--2025-E01E2B)
![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)

[Overview](#overview) · [Highlights](#highlights) · [Architecture](#system--control-architecture) · [Hardware](#hardware--port-map) · [Autonomous](#autonomous-routines--route-visualization) · [Driver controls](#driver-controls) · [Quickstart](#build--upload-quickstart) · [Layout](#repository-layout) · [Docs](#documentation) · [License](#license--credits)

</div>

---

## Overview

This repository holds Team **19359A**'s robot program for **High Stakes**, the 2024–2025 VEX V5 Robotics Competition game. It is a PROS project (kernel **4.1.1**) using **LemLib 0.5.5** for odometry, PID motion and `moveToPose` paths. All robot logic lives in a single file, [`src/main.cpp`](src/main.cpp), covering hardware setup, the LemLib chassis, subsystem control, autonomous routines and driver control.

The code on `main` is the version from the March 2025 state competition push. Its final commit adds a closing move to the programming skills routine.

> **Branch note:** the unmerged `worlds` branch (May 2025) contains a later rewrite with a different port layout. Everything documented here describes `main`.

## Highlights

* **Six-motor tank drivetrain.** Two three-motor groups on blue (6:1) cartridges, configured in LemLib as a 450 RPM drivetrain with 3.25" omni wheels and a 12.5 in track width. Drivers use tank control.
* **Tracking-wheel odometry.** A vertical and a horizontal rotation tracking wheel plus an IMU feed LemLib's odometry. Separate lateral and angular PID controllers handle point, pose and turn motions.
* **Distance-sensor pose resets.** `resetAutonPositionWithDistance()` uses left and right distance sensors to correct the robot's x or y position against the field walls during autonomous.
* **PID Lady Brown.** The wall stake mechanism is held at six preset angles by a dedicated PID loop (kP 1.5, kI 0, kD 5) using a rotation sensor, with named stages such as rest, ready, score and skills.
* **Colour-sorting intake.** An optical sensor and a distance sensor drive a state machine that detects opponent-coloured rings and reverses the intake briefly to eject them. The opponent colour is set by `opp_is_blue`.
* **Pneumatic subsystems.** Mogo clamp, intake lift, doinker arm, double-solenoid doinker claw and tipper on ADI ports A–F.
* **Programming skills autonomous.** `auton_skills()` is split into nine individually toggleable parts and is the routine currently called by `autonomous()`.
* **Brain-screen autonomous selector.** The three LCD buttons select between match routines (red/blue, positive/negative side, AWP), with live x, y and heading read-outs on the brain screen.

## System & control architecture

```mermaid
flowchart LR
    DRV["Driver control<br/>opcontrol() · tank drive"] --> CH
    AUT["Autonomous<br/>autonomous() → auton_skills()"] --> CH
    SEL["Brain LCD buttons<br/>auton selector"] -.-> AUT

    subgraph CH["LemLib Chassis"]
        ODOM["Odometry<br/>vertical + horizontal tracking wheels<br/>+ IMU"]
        PID["Lateral PID (10, 0, 30)<br/>Angular PID (2.77, 0, 20)"]
        MOTION["moveToPoint · moveToPose<br/>turnToHeading · swingToHeading"]
    end

    ODOM --> PID --> MOTION
    DIST["Distance sensors<br/>left 16 · right 17"] -->|"pose reset"| ODOM

    MOTION --> DRIVE["Drive motors<br/>left 5, 3, 4 · right 21, 1, 2"]

    DRV --> SUB
    AUT --> SUB
    subgraph SUB["Subsystems"]
        LB["Lady Brown PID<br/>motor 6 · rotation 8"]
        INTAKE["Intake + conveyor<br/>motors 9, 10"]
        SORT["Colour sort<br/>optical 11 · distance 12"]
        PNEU["Pneumatics<br/>clamp · intake lift · doinker · tipper"]
    end
    SORT --> INTAKE
    PNEU --> ADI["ADI ports A–F"]
```

## Hardware & port map

| Port | Device |
| --- | --- |
| 1, 2, 21 | Right drive motors (21 reversed in the motor group) |
| 3, 4, 5 | Left drive motors (4 and 5 reversed in the motor group) |
| 6 | Lady Brown (wall stake) motor |
| 7 | Inertial sensor (IMU) |
| 8 | Lady Brown rotation sensor |
| 9 | Front intake motor |
| 10 | Conveyor lift motor |
| 11 | Intake optical sensor |
| 12 | Intake distance sensor |
| 16 / 17 | Auton reset distance sensors, left / right |
| 19 / 20 | Horizontal / vertical tracking rotation sensors |

| ADI port | Pneumatic |
| --- | --- |
| A | Mogo clamp |
| B | Doinker arm |
| C | Doinker claw open |
| D | Intake lift |
| E | Doinker claw close |
| F | Tipper |

| Controller | Lateral | Angular |
| --- | --- | --- |
| kP / kI / kD | 10 / 0 / 30 | 2.77 / 0 / 20 |
| Slew | 20 | 0 |

Full details, including tracking-wheel diameters and offsets, PID exit conditions, Lady Brown stage angles, colour-sort thresholds and the pose-reset logic, are in [**docs/hardware-map.md**](docs/hardware-map.md).

## Autonomous routines & route visualization

| Routine | Status | Summary |
| --- | --- | --- |
| `auton_skills()` | **Active**: called by `autonomous()` | Nine-part programming skills run from `(-62.5, 0, 90)`: mogo grabs, ring collection, Lady Brown wall-stake scoring with distance resets, corner drop-offs, colour sorting, and a final move toward the centre |
| `red_negative()` | Implemented, selector commented out | Negative-side match routine starting at `(0, 0, 0)` |
| `blue_negative()` | Implemented, selector commented out | Rough mirror of `red_negative()` |
| `red_pos()` | Implemented, selector commented out | Positive-side routine with a doinker goal rush, starting at `(0, 0, -25.52)` |
| `red_awp()` | Implemented, selector commented out | Starts at `(-62.5, 12, -90)`, scores preload, clamps a mogo |
| `blue_pos()`, `blue_awp()` | Empty placeholders | Selectable on the brain screen but have no motions |

### Route visualizer

Autonomous routes from this repo can be drawn and stepped through with [**Route-Visualizer-for-LemLib**](https://github.com/the-akze/Route-Visualizer-for-LemLib) ([live app](https://the-akze.github.io/Route-Visualizer-for-LemLib/)), a browser tool by Akshat S (the-akze) that parses LemLib `setPose`, `moveToPoint`, `moveToPose`, `turnToPoint` and `turnToHeading` commands and animates the robot's poses on the VEX field.

The LemLib motion commands of each implemented routine are exported to [`docs/routes/`](docs/routes/). Paste one into the visualizer and press **Update**:

```cpp
chassis.setPose(-62.5, 12, -90);
chassis.moveToPose(-58, 15, 220, 1000, {.forwards=false, .lead=.6, .minSpeed=50});
chassis.moveToPose(-26, 23, -110, 1000, {.forwards=false, .lead=.6, .minSpeed=90});
chassis.turnToHeading(0, 500, {}, false);
chassis.moveToPose(-25, 42, 0, 1000, {.forwards=false, .lead=.6, .minSpeed=90});
```
*`red_awp()` motion commands, from [`docs/routes/red_awp.txt`](docs/routes/red_awp.txt).*

See [**docs/auton-routes.md**](docs/auton-routes.md) for the selector mapping, the skills part-by-part breakdown, tuning routines and visualizer caveats (for example, `swingToHeading` is not drawn, and sensor-based pose resets cannot be predicted).

## Driver controls

Tank drive: left stick Y controls the left side, right stick Y controls the right side.

| Input | Action |
| --- | --- |
| R1 | Toggle mogo clamp |
| R2 (held) | Intake forward |
| L2 (held) | Intake reverse, cycling the intake lift |
| L1 | Toggle doinker arm |
| B | Toggle doinker claw |
| Y | Toggle intake lift |
| Up | Toggle Lady Brown between score-main and score-pre |
| Right | Lady Brown to ready position |
| Down | Lady Brown to rest |
| Left | Toggle tipper |
| A | Toggle motor temperature display on the controller |
| X | Next temperature page (when the display is on) |

## Build & upload quickstart

Requires the [PROS CLI](https://pros.cs.purdue.edu/) (or the PROS extension for VS Code) with kernel 4.1.1 and LemLib 0.5.5, both already vendored in this repo.

```bash
git clone https://github.com/DuckyMaster546/vex_highstakes_19359A.git
cd vex_highstakes_19359A

pros build       # compile
pros upload      # upload to the V5 brain over USB or the controller
pros terminal    # open the serial terminal
```

Before uploading for a match, check `opp_is_blue` in `src/main.cpp` (marked `CHANGE ON UPLOAD`) so the colour sort rejects the right ring colour.

## Repository layout

```text
vex_highstakes_19359A/
├── src/
│   └── main.cpp                  # All robot code: hardware, LemLib chassis, subsystems, auton, driver control
├── include/
│   ├── main.h                    # PROS project header
│   ├── lemlib/                   # LemLib 0.5.5 headers
│   ├── pros/, liblvgl/, fmt/     # PROS kernel, LVGL and fmt headers
│   └── api.h
├── firmware/                     # PROS, LemLib and LVGL libraries and linker scripts
├── static/
│   └── example.txt               # LemLib template sample path (not loaded by main.cpp)
├── docs/
│   ├── hardware-map.md           # Ports, pneumatics, odometry, PID constants, driver controls
│   ├── auton-routes.md           # Autonomous routines, selector mapping, route visualizer guide
│   └── routes/                   # LemLib motion commands per routine, for the route visualizer
├── moved to speed up upload because files not needed at the time/
│   └── brain_screen_images.*     # Brain-screen image data kept out of src/ so it is not compiled
├── project.pros                  # PROS project metadata (kernel 4.1.1, LemLib 0.5.5)
├── Makefile, common.mk           # PROS build system
├── .gitignore
└── LICENSE
```

## Documentation

| Document | Contents |
| --- | --- |
| [docs/hardware-map.md](docs/hardware-map.md) | Smart ports, ADI pneumatics, tracking-wheel odometry, distance-sensor pose reset, chassis and Lady Brown PID constants, colour-sort state machine, driver controls |
| [docs/auton-routes.md](docs/auton-routes.md) | Active autonomous, brain-screen selector mapping, every match routine, skills `part1`–`part9` breakdown, tuning routines, route visualizer guide |
| [docs/routes/](docs/routes/) | LemLib motion commands for `auton_skills`, `red_negative`, `blue_negative`, `red_pos` and `red_awp`, ready to paste into [Route-Visualizer-for-LemLib](https://github.com/the-akze/Route-Visualizer-for-LemLib) |

## License & credits

Released under the [MIT License](LICENSE).

- **Team 19359A**, VEX V5RC High Stakes 2024–2025. Commit history includes contributions from Akshat S ([the-akze](https://github.com/the-akze)), [DuckyMaster546](https://github.com/DuckyMaster546) and Kidnapper.
- Built on [PROS](https://pros.cs.purdue.edu/) and [LemLib](https://lemlib.readthedocs.io/).
- Route visualization: [Route-Visualizer-for-LemLib](https://github.com/the-akze/Route-Visualizer-for-LemLib) by Akshat S.
