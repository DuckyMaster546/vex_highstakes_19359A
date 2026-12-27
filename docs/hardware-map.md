# Hardware, Port & Control Map

Everything on this page is taken directly from [`src/main.cpp`](../src/main.cpp) on `main` (the state-competition code, last updated March 2025). The project targets **PROS kernel 4.1.1** with **LemLib 0.5.5** (`project.pros`, project name `skills_vex_highstakes_19359A`).

> **Note on the `worlds` branch.** The unmerged `worlds` branch (May 2025) rewires the robot: different drive ports, a single intake motor, different pneumatics and sensor ports. The tables below describe `main` only.

## Smart ports

| Port | Device | Declaration in code | Notes |
| --- | --- | --- | --- |
| 1 | Right drive motor 2 | `rightMotor2(1)` | In `right_motor_group({-21, 1, 2}, ...)` |
| 2 | Right drive motor 3 | `rightMotor3(2)` | In `right_motor_group` |
| 3 | Left drive motor 2 | `leftMotor2(3)` | In `left_motor_group({-5, 3, -4}, ...)` |
| 4 | Left drive motor 3 | `leftMotor3(4)` | Reversed in `left_motor_group` (negative port) |
| 5 | Left drive motor 1 | `leftMotor1(5)` | Reversed in `left_motor_group` (negative port) |
| 6 | Lady Brown (wall stake) motor | `wallStakeMotor(6)` | Brake mode set to HOLD in `initialize()` |
| 7 | Inertial sensor (IMU) | `inertialSensor(7)` | LemLib odometry heading |
| 8 | Lady Brown rotation sensor | `wallStakeRotation(8)` | Feedback for the Lady Brown PID |
| 9 | Front intake motor | `frontIntake(9)` | |
| 10 | Conveyor lift motor | `conveyorLift(10)` | Driven opposite to the front intake by `runIntake()` |
| 11 | Intake optical sensor | `intakeOpticalSensor(11)` | Ring colour detection; LED PWM set to 100 |
| 12 | Intake distance sensor | `intakeDistanceSensor(12)` | Ring position for colour sort |
| 16 | Auton reset distance sensor (left) | `autonResetDistanceSensorLeft(16)` | Wall-distance odometry reset |
| 17 | Auton reset distance sensor (right) | `autonResetDistanceSensorRight(17)` | Wall-distance odometry reset |
| 19 | Horizontal tracking rotation sensor | `horizontal_encoder(19)` | |
| 20 | Vertical tracking rotation sensor | `vertical_encoder(20)` | |
| 21 | Right drive motor 1 | `rightMotor1(21)` | Reversed in `right_motor_group` (negative port) |

Drive gearset: both drive motor groups are constructed with `pros::v5::MotorGears::ratio_6_to_1` (blue cartridge). The LemLib drivetrain is configured with a **450 RPM** drivetrain, **3.25" new omni wheels** (`lemlib::Omniwheel::NEW_325`), a **12.5 in** track width and horizontal drift **2**. No gearset is specified in code for the Lady Brown, intake or conveyor motors.

## ADI pneumatics

| ADI port | Pneumatic | Declaration |
| --- | --- | --- |
| A | Mogo clamp | `clamp{'A'}` |
| B | Doinker arm | `doinkerArm{'B'}` |
| C | Doinker claw open | `doinkerClawOpen{'C'}` |
| D | Intake lift | `intakeLift{'D'}` |
| E | Doinker claw close | `doinkerClawClose{'E'}` |
| F | Tipper | `tipper{'F'}` |

The doinker claw is a double-solenoid arrangement: `doinkerClawSet(set)` writes `set` to the close port and `!set` to the open port.

## Odometry

| Tracking wheel | Sensor | Wheel diameter (in) | Offset (in) |
| --- | --- | --- | --- |
| Horizontal | `horizontal_encoder` (port 19) | `2.0 * 96.0 / 95.15` | 1.5 |
| Vertical | `vertical_encoder` (port 20) | `2.0 * 96.0 / 95.35` | 0.5 |

The IMU on port 7 is passed as the inertial sensor. There is no second vertical or horizontal tracking wheel (`nullptr`).

### Distance-sensor pose reset

`resetAutonPositionWithDistance(rightSensor)` reads the left or right distance sensor (millimetres converted to inches), adds a fixed offset from the robot centre (**5.875 in** right, **5.75 in** left) and rewrites the robot's x or y coordinate relative to the field wall at ±72 in, choosing the axis and sign from the current heading:

| Heading range | Facing | Coordinate rewritten |
| --- | --- | --- |
| 0–45° or 315–360° | Up (+y) | x |
| 135–225° | Down (−y) | x |
| 45–135° | Right (+x) | y |
| 225–315° | Left (−x) | y |

## PID constants

### LemLib chassis controllers

| Setting | Lateral | Angular |
| --- | --- | --- |
| kP | 10 | 2.77 |
| kI | 0 | 0 |
| kD | 30 | 20 |
| Anti-windup | 3 | 2.71166666666667 |
| Small error range | 1 in | 1° |
| Small error timeout | 100 ms | 100 ms |
| Large error range | 3 in | 3° |
| Large error timeout | 500 ms | 500 ms |
| Max acceleration (slew) | 20 | 0 |

### Lady Brown position PID

`lemlib::PID wallStakePID(1.5, 0, 5, 0, true)`, i.e. **kP 1.5, kI 0, kD 5**. `wallStakeLoop()` runs every driver-control loop and converts the rotation sensor reading to degrees (wrapping readings above 340° by subtracting 360°) before computing the error to the current stage target.

| Stage constant | Index | Target (rotation sensor degrees) |
| --- | --- | --- |
| `LB_REST` | 0 | 265 |
| `LB_READY_1` | 1 | 233 |
| `LB_SCORE_MAIN` | 2 | 124 |
| `LB_FORWARD` | 3 | 46 |
| `LB_SCORE_PRE` | 4 | 180 |
| `LB_SKILLS` | 5 | 90 |

## Intake & colour sort

- `runIntake(d)` runs the front intake at `200 * d` and the conveyor at `-200 * d`. `runIntakeSolo()` drives one of them, and `runIntakeDiffSpeed()` drives them at different fractions.
- `opp_is_blue = true` by default (marked `CHANGE ON UPLOAD`). With the opponent blue, opponent rings are hue **170–250** and alliance rings are hue **0–40**. With the opponent red, opponent rings are hue **0–40 or 300–360** and alliance rings are hue **170–250**.
- `intakeColorSortLoop()` is a state machine:
  1. `INTAKE_RUNNING`: intake at 0.8 speed; if an opponent ring is detected and the distance sensor reads under 200, go to the wait state.
  2. `INTAKE_FLICK_WAIT_DISTANCE`: intake at full speed until the distance reads under 194.
  3. `INTAKE_FLICK_BACKWARDS`: reverse at −0.9 for 80 ms to eject the ring, then return to running.
- `intakeColorSortLoopHOLD()` is the same machine at 0.4 speed that also stops when an alliance-colour ring is detected.
- Both run as PROS tasks (`autonIntakeColorSortTask`, `autonIntakeColorSortTaskHOLD`) that start suspended.

## Driver controls (`opcontrol()`)

The robot uses **tank drive**: left stick Y drives the left side, right stick Y drives the right side (`chassis.tank(leftY, rightY)`).

| Input | Action |
| --- | --- |
| Left stick Y / Right stick Y | Tank drive |
| R1 (new press) | Toggle mogo clamp |
| R2 (held) | Run intake forward |
| L2 (held) | Run intake in reverse and cycle the intake lift (down 400 ms, up 300 ms, then down) |
| L1 (new press) | Toggle doinker arm |
| B (new press) | Toggle doinker claw |
| Y (new press) | Toggle intake lift |
| Up (new press) | Toggle Lady Brown between `LB_SCORE_MAIN` and `LB_SCORE_PRE`; briefly reverse the conveyor |
| Right (new press) | Lady Brown to `LB_READY_1`; briefly reverse the conveyor |
| Down (new press) | Lady Brown to `LB_REST` |
| Left (new press) | Toggle tipper |
| A (new press) | Toggle motor temperature display on the controller screen |
| X (new press) | Next motor temperature page (only while the temperature display is on) |

When the temperature display is off, the controller screen shows `CLAMPED DOWN` or `CLAMPED UP`. The temperature pages cycle through Left 1–3, Right 1–3, Lady brown, Intake and Converyor (as spelled in code).

When neither R2 nor L2 is held, and the Right/Up buttons were pressed within the last 300 ms, the conveyor runs slowly in reverse (`runIntakeSolo(-0.1, INTAKE_CONVEYOR)`).
