# P1 · Localized Vacuum Cleaner (BSA)

| | |
|---|---|
| **Exercise** | [Localized Vacuum Cleaner](https://jderobot.github.io/RoboticsAcademy/exercises/MobileRobots/vacuum_cleaner_loc), Robotics Academy |
| **Topics** | Map registration, coverage planning (BSA), path following |
| **Code** | [`p1/`](https://github.com/JavideuS/RoboticaServicio/tree/main/p1) |
| **Status** | Finished |

**Related articles:** [[Main page|Blog-Robotica-de-Servicio]]

## Contents

1. [Goal](#1-goal)
2. [Pipeline](#2-pipeline)
3. [Map registration](#3-map-registration)
4. [Grid](#4-grid)
5. [Planning with BSA](#5-planning-with-bsa)
6. [Following the path](#6-following-the-path)
7. [Robustness: actuator noise and sensor delay](#7-robustness-actuator-noise-and-sensor-delay)
8. [Collision and stuck detection](#8-collision-and-stuck-detection)
9. [Visualization](#9-visualization)
10. [Results](#10-results)
11. [Limitations and future work](#11-limitations-and-future-work)

---

## 1. Goal

Clean as much of the house floor as possible with a vacuum cleaner that **knows its own position** and has a map. The coverage path is computed with **BSA** (*Backtracking Spiral Algorithm*) and then driven by a path-following controller.

Personally decided to focus mostly on the localization and control part since I believed that was the hardest part of the practice. This made me prioritize the registration and path-follower code. For registration I tried different approachs, like random, highly increasing number of points and different zone points, but decided that it was best to take known corner points to have the best pixel precision. Then for the controller I realized it was lagging a lot (more of a zigzag movevement rather that straight line with some deviations). This made me realize the robot was correcting from past positions because of the HAL lag, that is why I decided to change to ros2 topics instead of reducing velocities. At the end it helped creating smoother paths and cleaning more percentage of the map.

## 2. Pipeline

The solution is three scripts. Each one produces what the next one needs:

```
map_registration.py ──► map.yaml ──► bsa_planner.py ──► code.py
 control points          metres ↔      grid + BSA        sensors,
 → least squares         pixels        → waypoints       controller, GUI
```

| File | Runs | What it does |
|---|---|---|
| `extract_corners.py` | Once, offline | Helper for the registration: gets the wall corners used as control points from the simulator's house model and the map. |
| `map_registration.py` | Once, offline | Finds the transform between odometry (metres) and map pixels and saves it as `map.yaml`. |
| `map.yaml` | — | Resolution, origin and axis directions, plus the robot and cell sizes. |
| `bsa_planner.py` | Offline or from `code.py` | Turns the map into a grid, computes the BSA path and converts it to world waypoints. Does not depend on the simulator (Generic algorithm, no ros2/gazebo code). |
| `code.py` | In the exercise | Reads the sensors, calls the planner once and follows the path. |

`code.py` holds the same values as `map.yaml` in a dictionary, so only the Python files and the map have to be uploaded to the exercise.

## 3. Map registration

The planner works in pixels and the robot in metres. Without the transform between them the planner cannot know how many pixels a robot or a cell takes, and the waypoints cannot be sent to the robot.

### The model

The map is not rotated with respect to the world, only mirrored, so each axis is fitted on its own with a straight line:

```
col = origin_col + a · x
row = origin_row + e · y
```

`a` and `e` are pixels per metre (their sign gives the axis direction) and the origin is the pixel where odometry `(0, 0)` lands.

### How `map_registration.py` gets it

1. **Control points**: places known both in world coordinates `(x, y)` and as a pixel `(col, row)`.
2. **Least squares**, one line per axis.
3. **Sanity checks** on the assumptions:
   - the fit is repeated with the axes swapped (`x → row`); the worse one is discarded,
   - a free rotation + scale fit gives the angle between map and world. It comes out at 180° with a reflection, which confirms there is no real rotation, only the mirrored x axis.
4. **Report**: resolution, origin, error of each control point and RMS error.
5. **`--yaml map.yaml`** writes the result for the planner.

### Choosing the control points: guessed positions vs known edges

The fit is only as good as its control points, and each point has two halves: the world coordinate and the pixel. The world half is easy, because odometry in this exercise is exact. The pixel half is where the two approaches differ.

**Guessed positions (first attempt).** I drove the robot to ten more or less random places, wrote down its odometry and marked the pixel where it seemed to be on the map. The robot is not drawn on the map, so that pixel is a guess made by comparing the simulator view with the image. In open floor there is nothing nearby to judge against.

**Known edges (final version).** The control points are 12 **wall corners**. Their world coordinates come from the simulator's house model, and their pixel is the corner of the white area on the map, which can be read exactly: it is where the pixels change colour.

| | Guessed robot positions | Wall corners |
|---|---|---|
| Control points | 10 | 12 |
| How the pixel is obtained | By eye | Read off the image |
| RMS error | 17.4 px (0.17 m) | 1.4 px (0.014 m) |
| Worst point | 30.9 px | 2.2 px |
| Scale | 102.6 px/m | 100.1 px/m |
| Resolution | 0.009743 m/px | 0.009991 m/px |
| Origin (col, row) | (574.9, 412.3) | (577.8, 419.1) |

![Control points](images/p1/registration_points.png)

*Circle: where the control point is on the map. Dot: where the fitted transform puts it. The line between them is the error. Red: guessed robot positions. Green: wall corners.*

### Where the wall corners come from

They were not measured with the robot or the laser. Gazebo builds the house from a 3D mesh file, which is public in the simulator's repository, and the world file places it at (0, 0, 0) without rotation. Its vertices are therefore already in the same coordinates as the robot's odometry. `extract_corners.py` does the rest:

1. **Corners in metres**: the vertices of the mesh, leaving out the floor and dropping the height.
2. **Corners in pixels**: every 2×2 block of the map with exactly one or three white pixels. That is why the pixel values end in .5: the corner sits on the edge between pixels.
3. **Rough alignment**: the mesh is cut at the height of the laser to get the wall outline, and that outline is slid over the map (trying scales, origins and axis flips) until it lies closest to the black/white edges. Corners alone are too few for this step: many wrong alignments look just as good.
4. **Pairing**: each mesh corner is paired with the map corner under it, if there is one within 3 px. 15 pair up, and 12 that are spread over the whole house are kept.

The rough alignment of step 3 is only used to decide which corner goes with which. The transform in `map.yaml` is fitted afterwards, by least squares over the 12 points, like in the first attempt.

### How the point error becomes a path error

- **Origin error shifts everything.** The first origin is 7 px off in rows, so every waypoint is 7 cm too far in `y` before the scale error is even counted.
- **Least squares averages errors, it does not remove them.** With ten points whose errors are all 10–30 px, the average is still several pixels off. The per-point error list only helps to spot one bad point among good ones, not ten mediocre ones.
- **Spread matters.** Points close together fix the origin locally but leave the scale loose, so the control points should cover the whole map. The corners used reach from one side of the house to the other.
- **The exercise gives a check for free.** The statement says the robot is 35 px wide. The corner fit gives 35.0 px for 0.35 m; the first fit gave 35.9 px.

The robot is planned to pass 2 cm from the walls, so the registration has to be good up to centimers precision. Guessed positions were more than ten times worse than that; known edges are at that level.

The script still keeps the guessed points behind a `--clicked` option so that both results can be reproduced.

**A side experiment with the guessed points.** Some of those clicks were copied between points to keep them aligned (same `x` → same column), which shares one click's error between several points. To see how much that mattered, the script adds ±3 px of noise to the copied coordinates and repeats the fit 1000 times. The result moved by less than 0.2 px, so the copies were not the problem. The guesses themselves were.

### The resulting `map.yaml`

```yaml
image: mapgrannyannie.png
resolution: 0.009991        # m/px
origin_px: [577.75, 419.05]   # where odom (0,0) lands
axes: [-1, 1]
free_thresh: 128

robot_diameter: 0.35
safety_margin: 0.02
cell_size: 0.30
```

The resolution matches the exercise statement (a 0.35 m robot is 35 px).

Also important to mention that the whole map registration was done on the improved/corrected map of the practice, which is also uploaded in repository for reference

## 4. Grid

1. **Inflation**: obstacles are grown by the robot radius plus the safety margin (0.175 m + 0.02 m). Any free pixel left is a safe place for the robot centre.
2. **Cells** of 0.30 m, slightly smaller than the robot (0.35 m) so that neighbouring passes overlap.
3. **Grid offset**: every possible offset is tried and the one with the most usable cells is kept.
4. **Connections**: moving between two neighbouring cells is only allowed if the whole line between their centres is safe. This stops the path from crossing a table leg that sits between two valid cells.

### Why these values

Both were chosen by planning with several values and comparing the result, not from a formula.

| Cell size | Floor covered | Path steps |
|---|---|---|
| 0.25 m | 80.2 % | 704 |
| 0.28 m | 76.9 % | 550 |
| **0.30 m** | **78.5 %** | **494** |
| 0.3325 m (0.95 × diameter) | 74.6 % | 417 |
| 0.35 m (= diameter) | 75.2 % | 392 |

A cell a little smaller than the robot makes neighbouring passes overlap (14 % at 0.30 m), which is what a cleaning robot wants. But coverage does not rise steadily as the cell shrinks: it depends mostly on how the grid happens to line up with the walls, because a cell whose centre is too close to a wall is dropped and leaves a strip uncovered. 0.30 m is the best of the sizes close to the robot; 0.25 m gains under 2 points for 40 % more path.

| Safety margin | Floor covered | Repeated steps |
|---|---|---|
| 0.00 m | 85.0 % | 87 |
| 0.01 m | 80.1 % | 70 |
| **0.02 m** | **78.5 %** | **56** |
| 0.03 m | 77.5 % | 103 |

A smaller margin covers more, but the registration is only good to about 1.5 cm and the robot follows the line to about 1 cm, so 0.02 m is the smallest margin that still leaves room for both.

## 5. Planning with BSA

### The algorithm

- **Spiral**: the robot moves keeping a wall or an already-cleaned cell on one side. At each cell it tries, in order: turn towards that side, go straight, turn to the other side. This closes a spiral inwards.
- **Backtracking**: when no free cell is left around the robot the spiral ends. A BFS finds the nearest uncleaned cell, the robot travels there over cleaned cells and starts a new spiral.
- It ends when no reachable cell is left.

![BSA path being built](images/p1/bsa_plan.gif)

*The plan being built. Each colour is one spiral, thin grey lines are backtracking moves, and the light area is what the robot body has covered so far.*

### Improvements over the basic version

| Improvement | Why |
|---|---|
| **One-cell pockets are swept on the way past** | A neighbour that can only be entered from the current cell used to be left behind as a single hole, and cost a whole backtrack later. Now the robot steps in and out immediately. |
| **Best of 8 spirals** | The spiral can keep the wall on the left or on the right and leave the start in any of 4 directions. Planning is cheap, so all 8 are computed and the cheapest to drive is kept (steps + 2 × turns). |

### Measured effect

| | Before | After |
|---|---|---|
| Spirals | 17 | 9 |
| Path steps (440 cells) | 505 | 494 |
| Repeated steps | 67 | 56 |
| Waypoints after simplifying | 235 | 129 |

| Before | After |
|---|---|
| ![BSA before](images/p1/bsa_before.png) | ![BSA after](images/p1/bsa_after.png) |

*Each colour is one spiral; thin grey lines are backtracking moves.*

To be fair about what improved: the number of spirals halves, but the path length barely changes. Spirals that "do not close" are inherent to BSA in a house with several rooms: the ring that follows the wall leaves through the door instead of closing inside the room.

## 6. Following the path

The controller is **reactive and position-based**: on every cycle (20 Hz) it reads where the robot actually is, compares it with where the path says it should be, and steers to reduce the difference. It never assumes that a command was carried out exactly.

The robot does not chase the next point, it follows the **segment** A→B:

- `along`: how far it has moved along the segment. The waypoint is reached when less than 2 cm is left.
- `cross`: how far it is to the side of the line. Used to steer back onto it.

Desired heading:

```
target = segment_angle − atan(k_ct · cross)
```

When the robot is on the line the target is the segment direction; the further off it is, the more the target bends back towards the line.

Two modes:

- **Turn in place** at the start of each segment, until the heading error is under 2°.
- **Drive**: angular speed proportional to the heading error; linear speed reduced when approaching the end of the segment.

Chasing the point directly made the heading jump when close to it (zigzag), and "reached" could fire while the robot was still off the line.

**Why correct at all.** A turn ends within 2° of the target, and 2° over a 3 m segment is 10 cm to the side. Commands are also sent in steps of 1/20 s, so nothing stops exactly where intended. The correction is what removes those errors, and it is the same mechanism that absorbs actuator noise (section 7).

### Settings

The constants are grouped by what they belong to: facts about the robot, path following and safety.

| Setting | Value | What it does |
|---|---|---|
| `v_max` | 0.5 m/s | Top speed on straight segments |
| `v_min` | 0.06 m/s | Speed for the last centimetres of a segment |
| `w_max` | 1.5 rad/s | Top turn rate |
| `w_min` | 0.15 rad/s | Keeps the end of a turn from crawling |
| `k_turn` | 3.0 | Turn-in-place gain |
| `k_w` | 2.5 | Heading gain while driving |
| `k_ct` | 2.0 rad/m | How hard to pull back onto the line |
| `k_v` | 2.0 (m/s)/m | Slows down near the end of the segment |
| `turn_start` | 30° | Heading error above which the robot stops and turns in place |
| `turn_done` | 2° | Turning ends below this |
| `reach_tol` | 0.02 m | A waypoint counts as reached with this much left |
| `front_min` | 0.12 m | Laser distance below which the robot will not drive on |
| `stuck_s` | 2 s | Driving this long without getting closer counts as a collision |
| `back_s`, `back_v` | 1 s, 0.15 m/s | Reverse after a collision |

The rule behind the gains is that the heading loop has to be clearly faster than the loop that pulls the robot back to the line, or the two fight and the robot weaves. At top speed the line correction acts at `v_max · k_ct` = 1.0 per second and the heading correction at `k_w` = 2.5 per second. These values only work with fresh sensor data (section 7).

## 7. Robustness: actuator noise and sensor delay

Two things can make the robot leave the path: the actuators not doing exactly what they are told, and the controller reacting to old information. I tested both.

### Actuator noise

**In this simulator there is none.** I sent constant speeds and compared them with the robot's real motion, sample by sample:

| Commanded | Actual (from the pose) | Spread between samples |
|---|---|---|
| 0.300 m/s straight | 0.3000 m/s | 0.00000 |
| 1.000 rad/s in place | 1.0000 rad/s | 0.00005 |
| 0.200 m/s with 0.500 rad/s | 0.2000 m/s, 0.5000 rad/s | 0.00016 |

**So I injected it**, to check that the controller would cope on a robot that does have it. Every command was altered before being sent: 10 % random error on the linear and angular speed, a constant pull to one side (0.08 rad/s) and random jitter on the turn rate (0.10 rad/s).

| Full route | Exact actuators | Noisy actuators |
|---|---|---|
| Completed | Yes, 583 s | Yes, 581 s |
| Waypoints skipped | 0 | 0 |
| Floor covered | 78.1 % | 79.6 % |
| Closest the centre got to an obstacle (robot radius 17.5 px) | 20 px | 19 px |

Distance from the planned line while moving, over the first 225 s of each run:

| | Mean | 95 % of the time under |
|---|---|---|
| Exact actuators | 0.3 px | 1.0 px |
| Noisy actuators | 1.2 px | 2.0 px |

With that noise the robot stays about 1 cm from the line and never comes closer to a wall than planned.

### Sensor delay

**Symptom.** In the first version the robot sometimes moved well and sometimes seemed to lose its position and orientation: it overshot turns, weaved along straight lines and ended up scraping walls. It looked like actuator error.

**What I measured.** I compared the pose returned by `HAL` with the one the simulator was publishing at that same moment:

| Measurement | Result |
|---|---|
| Age of `HAL.getPose3d()` | 0.5–0.6 s |
| Loop cycles in which the pose changes | about 20 % |
| Age of `HAL.getLaserData()` | 0.5–0.6 s |

**Why it happens.** `HAL` handles incoming messages in a thread that processes one message every 1/30 s. About 60 arrive per second: odometry at 20 Hz, and the laser at 20 Hz twice (once for the laser, once for the simulated bumper). The queues hold 10 messages and are always full, so what is read is always the oldest message in the queue.

At 0.3 m/s, half a second is 15 cm; at 1 rad/s it is almost 30°. A reactive controller is only as good as the information it reacts to: here it was correcting an error that no longer existed.

**Fix.** The source of the pose is the same (the `/vacuum_cleaner/odom` topic, which is the localization the exercise provides). What changes is how it is read: the program subscribes directly to `/vacuum_cleaner/odom` and `/vacuum_cleaner/laser/scan` with a queue of size 1, so it always has the newest message. Speed commands are still sent with `HAL.setV` and `HAL.setW`.

### Same controller, two ways of reading

To isolate the effect I ran the final controller twice with the same map, plan and gains, changing only where the pose and laser come from. First 225 s of each run:

| | Read through `HAL` | Read directly (queue of 1) |
|---|---|---|
| Distance driven | 11.2 m | 54.2 m |
| Distance from the planned line, mean | 6.1 px | 0.3 px |
| Distance from the planned line, 95 % under | 13.0 px | 1.0 px |
| Closest the centre got to an obstacle (robot radius 17.5 px) | 17.0 px (touching) | 20 px |
| Share of the time moving forward | 13 % | 64 % |

| Read through `HAL` | Read directly |
|---|---|
| ![Through HAL](images/p1/read_through_hal.png) | ![Direct](images/p1/read_direct.png) |

*Planned path in light green, real trajectory in blue, same 225 s. Green dot: start. Red dot: where the robot was when the time ran out.*

With the delayed pose the robot zigzags across the line and keeps stopping to re-aim: by the time it sees that it has reached the right heading it has already gone past it, so it corrects the other way. Fresh data is also what allowed the higher gains and the higher speed (0.3 → 0.5 m/s): with half a second of delay those gains do not work, and the first version had to be slow and heavily smoothed to move at all.

The comparison also puts the two problems in proportion: half a second of sensor delay did far more damage than a 10 % actuator error.

### Design decision: HAL to command, my own subscriber to read

`HAL` is the interface the exercise provides so that the robot can be programmed without writing any ROS. That is a good trade for getting started, and I still use it for what it does well. I stopped using it to read the sensors, for these reasons:

- **Sending is not affected.** `HAL.setV` and `HAL.setW` publish the command immediately; there is no queue in between. The delay only exists on the reading side.
- **Reading through `HAL` costs half a second**, and the comparison above shows what that does to a position-based controller.
- **The alternative to fresh data is a worse controller.** With the delayed pose I would have to drive slowly, smooth every command and accept more deviation, or predict the current pose from old data and my own commands. Both mean fighting the controller to work around a reading problem.
- **A subscriber is the smaller change.** It is about 30 lines, it reads the same topics `HAL` reads (they are listed in the exercise documentation), and nothing else in the program depends on how the data arrives.

What I give up: the program now depends on ROS directly, so it is a little less simple than a pure `HAL` solution, and it would need changing if the topic names changed.

## 8. Collision and stuck detection

The bumper is disabled in this exercise: `HAL.getBumperData()` is generated from three laser rays (60°, 90° and 120°, closer than 0.25 m), so it adds nothing the laser does not already give. Two checks are used instead:

| Check | Condition | Reaction |
|---|---|---|
| **Laser** | Something ahead is so close that the robot body would touch it before reaching the waypoint | Stop and skip that waypoint |
| **No progress** | The robot is told to drive and has not got 1 cm closer to the waypoint in 2 s | Reverse for 1 s at 0.15 m/s and skip that waypoint |

Every skip is printed with its reason, and the number of skipped waypoints is printed at the end.

To test them I shifted the map 22 px on purpose and removed the safety margin: both checks fired and the robot kept going without hanging. In a normal run neither of them fires.

## 9. Visualization

![GUI with arrows](images/p1/gui_arrows.png)

| Element | Meaning |
|---|---|
| Green line with arrowheads | Planned path and the direction it will be driven |
| Grey | Floor already cleaned (robot footprint) |
| Blue arrows | Direction actually driven, one every 0.40 m |
| Red arrow | Robot and its heading |
| Red dot | Start |

In the exercise interface the two views sit side by side: on the left the exercise's own map, which paints what the robot has cleaned and gives the score; on the right the view drawn by my program.

![Exercise interface at the end of a run](images/p1/exercise_final.png)

## 10. Results

| | First version | Final version |
|---|---|---|
| Path completed | No (stopped at 160 s, 27 waypoints in) | Yes, in about 600 s |
| Waypoints skipped | 12 of 27 | 0 of 129 |
| Waits for being stuck | 2 | 0 |
| Free floor covered | 12 % in that time | 82.90% |
| Closest the centre got to an obstacle | 16.6 px (scraping) | 20 px (as planned) |

| Before | After |
|---|---|
| ![Trajectory before](images/p1/trajectory_before.png) | ![Trajectory after](images/p1/trajectory_after.png) |

*Real trajectory of the robot (blue) and floor covered (light green).*

The full run, 30 times faster than real time:

![Full run, time-lapse](images/p1/run_timelapse.gif)

Full video: [youtu.be/5Br2pqBkWkQ](https://youtu.be/5Br2pqBkWkQ)

## 11. Limitations and future work

- **Coverage tops out near 83 %**: the grid is fixed and shared by the whole house, so strips next to the walls are left uncovered and the robot does not go under the dining table.
- **Spirals that do not close**: BSA follows the outline of the whole house. Planning room by room would give cleaner spirals.
- **The plan is sensitive to the safety margin**: with 0.03 m instead of 0.02 m the path came out with almost twice as many repeated steps.
- **About a third of the time goes into turning in place**: rounding the corners would reduce it.
- **The registration relies on the simulator's house model.** A real robot has no mesh file to read. There the control points would have to be measured, for example by parking the robot, taking a laser scan and fitting it to the walls of the map.

Overall I would say I got a good practice and started familizaring with Unibotics platform ))
