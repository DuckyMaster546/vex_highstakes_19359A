# Autonomous Routines & Route Visualization

All routines live in [`src/main.cpp`](../src/main.cpp) on `main`. Coordinates are LemLib field coordinates in **inches**, and headings are in **degrees**. The motion commands of each routine are also exported as plain text under [`docs/routes/`](routes/) so they can be pasted straight into the route visualizer described below.

## What runs in `autonomous()`

`autonomous()` calls `auton_init()` (suspends both colour-sort tasks and lowers the intake lift) and then **`auton_skills()`**. The brain-screen selector and the match routines are present in the file but commented out inside `autonomous()`:

```cpp
// AUTON SKILLS
auton_skills();

// AUTON
// screenSetup();
// if (selectedAuton) { ... }
```

## Brain-screen selector

`initialize()` registers the three brain LCD buttons, and each press toggles a flag. `screenSetup()` maps the flag combination to a routine:

| LCD button 0 (`zeroPressed`) | LCD button 1 (`onePressed`) | LCD button 2 (`twoPressed`) | Label on screen | Routine |
| --- | --- | --- | --- | --- |
| on | on | off | `BLUE POS` | `blue_pos()` |
| on | off | off | `BLUE NEG` | `blue_negative()` |
| off | on | off | `RED POS` | `red_pos()` |
| off | off | off | `RED NEG` | `red_negative()` |
| on | any | on | `BLUE AWP NEG` | `blue_awp()` |
| off | any | on | `RED AWP NEG` | `red_awp()` |

## Routine summary

| Routine | Implemented? | Start pose | Motion commands | What it does (from the code and its comments) | Route file |
| --- | --- | --- | --- | --- | --- |
| `auton_skills()` | Yes, active in `autonomous()` | `(-62.5, 0, 90)` | 79 | Nine toggleable parts (`part1`–`part9`, all `true`): mogo grabs, ring collection, Lady Brown wall-stake scoring with distance-sensor resets, corner drop-offs, colour sorting, and a final move toward the centre | [`auton_skills.txt`](routes/auton_skills.txt) |
| `red_negative()` | Yes | `(0, 0, 0)` | 16 | Lady Brown to skills position, backs into a mogo and clamps, collects rings around the negative side, ends with Lady Brown at the skills position | [`red_negative.txt`](routes/red_negative.txt) |
| `blue_negative()` | Yes | `(0, 0, 0)` | 16 | Roughly mirrors `red_negative()` across the y-axis (x coordinates and headings flipped), with a different mogo approach (`moveToPose(30, -20, -120)` instead of `moveToPoint(-31, -21)`) and shorter timeouts | [`blue_negative.txt`](routes/blue_negative.txt) |
| `red_pos()` | Yes | `(0, 0, -25.52)` | 10 | Doinker goal rush, backs up, clamps a mogo, scores, releases the mogo and finishes with a right-side swing turn to 50.97° | [`red_pos.txt`](routes/red_pos.txt) |
| `red_awp()` | Yes | `(-62.5, 12, -90)` | 5 | Runs the intake briefly (comment: scores preload on alliance stake), makes two backward \`moveToPose\` moves with the Lady Brown at \`LB_FORWARD\`, clamps, then backs toward \`(-25, 42)\` and resumes the colour-sort task | [`red_awp.txt`](routes/red_awp.txt) |
| `blue_pos()` | **Empty function body** | – | 0 | Placeholder | – |
| `blue_awp()` | **Empty function body** | – | 0 | Placeholder | – |

"Motion commands" counts `setPose`, `moveToPoint`, `moveToPose`, `turnToHeading` and `swingToHeading` calls outside comments.

## Programming skills breakdown (`auton_skills()`)

| Part | Comment in code | Key actions |
| --- | --- | --- |
| `part1` | grabs mogo, puts 2 rings on mogo, and gets one ring into ladybrown | Scores preload, drives to the first mogo, resets pose with the left distance sensor, clamps, anti-jam conveyor pulse, collects rings past the wall stake |
| `part2` | moves to wallstake, scores 2 rings on wallstake | Aligns in front of the wall stake, loads Lady Brown, resets with the right distance sensor, scores, backs off |
| `part3` | moves toward corner 1, scores 4 more rings onto stake | Sweeps rings along the wall, works the corner, drops the mogo in the corner and releases the clamp |
| `part4` | grabs mogo, puts 2 rings on mogo, and puts one ring into ladybrown | Mirror of part 1 across the x-axis: grabs mogo 2 |
| `part5` | moves to wallstake, scores 2 rings onto wallstake | Mirror of part 2: second wall stake, resets with the left distance sensor |
| `part6` | moves toward corner 2, scores 4 more rings onto stakes, gets ready to go to corner 3 | Mirror of part 3, drops mogo in corner 2, resets with the left distance sensor |
| `part7` | from tl corner to stake at 48,0 | Crosses through the middle, works the top corner, aligns to and clamps the next mogo |
| `part8` | – | Resets with the right distance sensor, resumes the colour-sort task while working the corner, then suspends it |
| `part9` | – | Lady Brown to skills position, drives toward the centre `(0, 0, -45)`. The last commit message notes the climb "went wrong way". |

Each part can be disabled individually with its `#define partN true` flag; when an earlier part is off, some parts set their own starting pose.

## Tuning & test routines

These are defined but not called from `autonomous()`:

| Routine | Purpose |
| --- | --- |
| `auton_pid_tuning_lateral()` / `auton_tuning_lateral()` | Move 24 in forward for lateral PID tuning |
| `auton_tuning_angular()` | Turn to 90° |
| `auton_tuning_angular_steady_state_error()` | Turns from 100° to 180° in 10° steps with pauses |
| `auton_curve_test()` | `moveToPose(-24, 48, -90)` |
| `auton_ladybrown_move_test()` | Drives forward and back while cycling Lady Brown stages 2 and 5 |
| `auton_skills_test()` | Wall-stake scoring sequence fragment |
| `auton_move_fwd_only()` | Moves 10 in forward |
| `thing()` | Intake / clamp test fragment using the HOLD colour-sort task |

## Visualizing routes with Route-Visualizer-for-LemLib

[**Route-Visualizer-for-LemLib**](https://github.com/the-akze/Route-Visualizer-for-LemLib) is a browser-based autonomous route visualizer for LemLib code, made by Akshat S ([the-akze](https://github.com/the-akze)). Live app: [the-akze.github.io/Route-Visualizer-for-LemLib](https://the-akze.github.io/Route-Visualizer-for-LemLib/).

It takes pasted LemLib C++ and draws the robot at each resulting pose on a VEX field (skills or match image), with a slider and animation to step through the route, adjustable robot size, and mouse read-outs of field coordinates. Its parser recognises `setPose`, `moveToPoint`, `moveToPose`, `turnToPoint` and `turnToHeading`.

To visualize a route from this repo:

1. Open the [live visualizer](https://the-akze.github.io/Route-Visualizer-for-LemLib/).
2. Copy one of the files in [`docs/routes/`](routes/), for example [`docs/routes/auton_skills.txt`](routes/auton_skills.txt), into the code panel (replacing the sample code).
3. Press **Update** (⌘/Ctrl + Enter) and scrub the slider or play the animation.
4. Pick **Skills** or **Match** in the Field dropdown.

Caveats when pasting code directly from `src/main.cpp`:

- `swingToHeading` is not one of the parsed commands (used once, at the end of `red_pos()`), so that final swing is not drawn.
- `red_pos()` calls `chassis.turnToHeading(0,500,{.direction=dir_ccw})`. The heading argument is numeric, so the target heading is still read.
- `resetAutonPositionWithDistance()` calls change the pose at runtime based on sensor readings; the visualizer cannot know those corrections, so drawn poses after a reset are approximate.
- Lines that are not chassis motion commands are ignored by the visualizer.

### About `static/example.txt`

`static/example.txt` is the sample path asset shipped with the LemLib 0.5.5 template: a [path.jerryio](https://path.jerryio.com) export in "LemLib v0.4.x (inch, byte-voltage)" format whose metadata names the *VRC 2024 - Over Under* field. `src/main.cpp` never loads it (there is no `ASSET` or `follow()` call), so the autonomous routines in this repo are sequences of `moveToPoint` / `moveToPose` / `turnToHeading` commands rather than pure-pursuit path files.
