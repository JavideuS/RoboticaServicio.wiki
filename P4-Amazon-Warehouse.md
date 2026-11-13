# P4 · Amazon Warehouse

| | |
|---|---|
| **Exercise** | [Amazon Warehouse](https://jderobot.github.io/RoboticsAcademy/exercises/MobileRobots/amazon_warehouse/), Robotics Academy |
| **Topics** | OMPL, configuration space and inflated obstacles, footprint collision checking, SE2 and Reeds-Shepp planning, narrow passages, Ackermann path following |
| **Code** | [`p4/`](https://github.com/JavideuS/RoboticaServicio/tree/main/p4) |
| **Status** | Finished |

**Related articles:** [[Main page|Blog-Robotica-de-Servicio]] · [[P1 · Localized Vacuum Cleaner|P1-Localized-Vacuum-Cleaner]] (map registration) · [[P3 · Autoparking|P3-Autoparking]] (Ackermann robot, Reeds-Shepp)

## Contents

1. [Goal](#1-goal)
2. [Pipeline](#2-pipeline)
3. [The warehouse](#3-the-warehouse)
4. [Knowing the robots](#4-knowing-the-robots)
5. [Picking up a rack](#5-picking-up-a-rack)
6. [Stage 1: point robot, inflated obstacles](#6-stage-1-point-robot-inflated-obstacles)
7. [Stage 2: the real shapes](#7-stage-2-the-real-shapes)
8. [Stage 3: the Ackermann robot](#8-stage-3-the-ackermann-robot)
9. [Following the paths](#9-following-the-paths)
10. [Problems found](#10-problems-found)
11. [Results](#11-results)
12. [Limitations and future work](#12-limitations-and-future-work)

---

## 1. Goal

A logistics robot has to move the **six racks** of Warehouse 1 from their row to a drop zone, one at a time: drive under a rack, lift it, carry it, put it down. Paths are planned with **OMPL**. The statement asks for three stages, each closer to the real robot:

| Stage | Robot | Model for planning |
|---|---|---|
| (a) | square "holonomic" robot | a point, with the obstacles inflated |
| (b) | the same robot | its real shape, no inflation; a different shape going (the robot) and coming back (the robot carrying the rack) |
| (c) | rectangular Ackermann robot | its real shape and its motion constraints (it cannot turn in place) |

Once a rack has been moved the map has to change: it is no longer in the row, it is in the drop zone. The statement allows removing delivered racks from the scene by hand; here the code redraws each rack where it left it and all six stay.

![All three stages, final state](images/p4/stages_final.png)

*The GUI at the end of each 6-rack run. Blue: racks; green: drop slots; yellow: the last path; red: the robot. Stage 1 also shows the inflated obstacles in mid gray.*

## 2. Pipeline

| File | What it does |
|---|---|
| `warehouse.py` | The map: world ↔ pixel transform, racks, drop slots, the obstacle grid and an exact footprint check |
| `robot.py` | The robots' own data, measured in the sim: size, speeds, acceleration limits loaded and empty, turning point, lift tolerance |
| `sensors.py` | Odometry read from ROS with a queue of 1 (not through `HAL`) |
| `planner_point.py` | Stage 1: point robot, OMPL `RealVectorStateSpace(2)` |
| `planner.py` | Stage 2: OMPL `SE2StateSpace`, straight lines and turns in place |
| `planner_ackermann.py` | Stage 3: OMPL `ReedsSheppStateSpace` |
| `controller.py` | Stages 1-2: turn in place, drive straight, ramped |
| `controller_ackermann.py` | Stage 3: follows a Reeds-Shepp path one gear at a time (ported from P3) |
| `view.py` | Map, racks, slots, path and robot drawn in the exercise's GUI |
| `code.py` | The mission, as a state machine; `STAGE = 1, 2 or 3` at the top picks the planner and the robot |

```
for each rack, 0 to 5:
  to_rack ──► lift ──────────► to_drop ──► putdown ──► (next rack)        ──► park ──► done
  plan to     platform within   plan with    redraw the                   all racks
  under it    lift_off of its   the rack's   rack in the                  moved
              centre? lift.     shape to     map where
              else correct      its slot     it was left
```

The mission, the map, the drop zone and the GUI are the same for the three stages; only the planner (and for stage 3 the robot and the controller) change.

## 3. The warehouse

### The map

The GUI map, `images/map.png` (415 × 279 px), comes with no transform to the world. The exercise also ships a ROS map, `maps/map.pgm` with its `map.yaml` (0.05 m/px, origin at (−6.93, −10.4)), and is exactly `map.pgm` **turned 90° counter-clockwise**. With that, the yaml gives

```
col = (10.35 − y) / 0.05 − 0.5        row = (7.02 − x) / 0.05 − 0.5
```

In case it may change and to verify the map, `map_registration.py` checks it the P1 way, against **the 24 rack legs**: their world positions come from the world file and they are small dark blobs on the map. The yaml fits them within **about 1 px (5 cm) rms**. The GUI's own formula for the robot marker (`map.py` in the exercise) is 3.5 px (18 cm) off, so the marker in the browser looks a little off our paths; that is the GUI, not the code.

The world file also puts the racks at x = 3.84, not the 3.728 the exercise page says.

### Two kinds of obstacles

The rack tops are 0.435 m up and both robots are lower, so an **empty robot drives under racks**: only the 4 × 4 cm legs are in its way. A **lifted rack** is at the height of the other rack tops, so for a loaded robot every other rack is a full 2.02 × 0.84 m block. `warehouse.Grid` builds both layers from the map:

- **floor**: the map as it is (legs only), for the empty robot
- **loaded**: every other rack painted as a block, the carried one's legs cleared

Racks that have been moved are cleared from their old place and their legs drawn at the new one, so each plan sees the warehouse as it is now. Free is a white pixel; the gray "unknown" inside the big shelves counts as blocked.

### Collision checking

All three stages need one question answered: *is this rectangle at (x, y, yaw) clear?* `Grid.footprint_free` answers it exactly against the blocked pixels (each one a 5 cm square), with the distance transform of the map as a quick yes or no first: if the nearest obstacle is further than the rectangle's half diagonal it is free, if it is closer than its half width it is not, and only in between the nearby pixels are checked one by one. Against a brute-force check on 6 000 random poses it gave **no wrong answers, in 30–50 µs per check**.

### The drop zone

The floor next to the spawn has squares painted on it (yellow, about 2.1 × 2.5 m each; they are not on the map). Two are empty and two hold boxes; I measured their corners by moving the robot onto them in Gazebo. Six slots fit, all with the rack lengthwise along x: one beside the boxes in B (only 0.3–0.7 m of y fits), two in C, two in D, one in the 0.9 m strip left in E. Neighbours end up 0.26–0.61 m apart. Rack *i* goes to slot *i*, and racks are taken in order from one end of the row to the other, which keeps it systematic and puts the hardest slot (B, right next to the spawn) first, while the zone is still empty.

![Warehouse](images/p4/warehouse.png)

*Warehouse 1 as the planner sees it: racks 0–5 where they start, the six slots, the floor squares, the spawn (the robot faces +x, up) and where the robot parks at the end.*

## 4. Knowing the robots

### The "holonomic" robot is a differential drive

| | Measured |
|---|---|
| Sideways command (`linear.y`) | does nothing: it is gz `DiffDrive` |
| Speed and turn rate | exact: 0.301 m/s for 0.3, 1.004 rad/s for 1.0, reached in 0.09 s |
| Turning in place | about its wheel axle, **5 cm ahead of the odometry point** |
| Size | body 0.532 m square, platform 0.55, wheels out to ±0.298 → **0.55 × 0.6 m** (the page says 0.3 × 0.3) |
| Odometry | = the true world pose (matches `gz model -p`), 50 Hz |
| Sensors | **none**: `HAL` subscribes to `/logistic_robot/laser/scan` but nothing publishes it, and `HAL.getLaserData()` would wait forever |

So "holonomic" here means it can turn in place, not that it can move sideways: the whole body turns, and a carried rack turns with it.

### The Ackermann robot

| | Measured |
|---|---|
| Size | **1.15 × 0.53 m** (the chassis mesh, also its collision shape) |
| Odometry point | midway between the axles (±0.244 m), under the platform |
| Speed | 97–99 % of the commanded |
| Tightest circle | **0.83 m radius at the rear axle**, the same on both sides and both ways (the 0.64 rad steering limit in the URDF would give 0.65) |
| Steering lag | 90 % of the curvature after 0.4–0.9 s forwards, **about 2 s backwards** |
| Lift | 0.25 m of travel, raises a rack 6.7 cm |

Much better behaved than the P3 car: no speed or curvature correction is needed.

### Same sensor delay as other practices

`HAL` spins all its subscriptions in one thread that takes one callback and sleeps 1/30 s, and here `/clock` alone sends 500 messages a second into the same executor. Measured while turning, **`HAL.getPose3d()` is 0.22 s old on average (0.28 max) and only changes on one read in five**. `sensors.py` subscribes to the odometry with a queue of 1 in its own thread: at most 0.02 s old. Same fix as in P1–P3: `HAL` to command, my own subscriber to read.

## 5. Picking up a rack

There is no attach joint: the rack only **rides on the platform by friction** (both surfaces μ = 10⁶, the rack top weighs 0.1 kg). 

Before planning decided to do a little test to understand lift, drive, turn, stop and reverse with the rack.

| | Holonomic robot | Ackermann robot |
|---|---|---|
| Lift | rack up 10.3 cm, tilted 2.4° (the robot rests pitched on its casters) | rack up 6.7 cm, level |
| Speed changes not ramped (the plugins reach any speed in < 0.1 s) | stopping from 1 m/s slides the rack **5 cm** | the rack slides **21 cm** and tilts 3.4° |
| Ramped to 0.5 m/s² (and 0.5 rad/s²) | **≤ 1 mm**, also reversing, at 1 m/s and turning in place at 1 rad/s | **≤ 4 mm**, through full lock arcs both ways and a 1 m/s reverse |
| Lifted off centre | 0.2 m fine; 0.35 m tips it 5.9°, and a fast turn then spun it 41° on the platform | 0.15 m already tips it 3.7° (its platform is only 0.28 × 0.2 m) |

So: **every speed change is ramped** (the controllers do it, with the loaded limits while carrying), and the robot must lift within **10 cm** (holonomic) or **5 cm** (Ackermann) of the rack's centre; if it is further, it corrects before lifting (section 2). Turning in place and reversing with a rack are both fine.

## 6. Stage 1: point robot, inflated obstacles

### The idea

A point is easy to plan for; the robot is not a point. The classic trick is to **grow the obstacles by the robot's radius** and plan for its centre: wherever the centre is clear of the grown obstacles, the robot fits. Here the radius is that of the circle the robot sweeps when it turns in place (its farthest point from the turning centre), so that circle covers every heading and **heading does not need planning at all**:

| | Radius |
|---|---|
| Empty (0.55 × 0.6 m, turning 5 cm off centre) | 0.44 m |
| Loaded (the 2.02 × 0.84 m rack) | 1.16–1.17 m |

Plus a 0.05 m margin and half a pixel. Growing the obstacles is the same as asking the map's distance transform "is the nearest obstacle further than the radius?", which is how `planner_point.py` checks a point; `view.py` draws the grown obstacles in mid gray.

![Inflated obstacles](images/p4/inflation.png)

*Mid gray: where the centre of the point robot cannot be, empty (left) and carrying rack 2 (right). Green: the drop slots, all inside the gray once loaded.*

Everything else is OMPL's stock pieces: `RealVectorStateSpace(2)`, a state validity checker, OMPL's own motion validator (states every 2 cm along each segment), the path length objective, RRT* for 2 s and OMPL's `PathSimplifier`. The robot turns to face each corner, drives to it, and at the end turns to the goal's heading (always safe: the circle already covers every heading).

### What inflation costs

**Between racks.** The 0.44 m circle needs 1.03 m to pass between two neighbouring racks' legs; there is about 1.02. So the point robot cannot slip in between racks and drives into the row from an end, along it under the racks:

| Spawn → under rack | 0 | 1 | 2 | 3 | 4 | 5 |
|---|---|---|---|---|---|---|
| Stage 1 | 4.61 m | 6.33 m | 8.17 m | 7.97 m | 7.93 m | 10.58 m |
| Stage 2 | 4.30 m | 4.17 m | 4.91 m | 6.55 m | 7.89 m | 9.84 m |

![Stage 1 against stage 2](images/p4/stage1_vs_2.png)

*The same trip, spawn to under rack 2. Left: the circle does not fit between the legs (gray), so it goes round the end of the row. Right: the real rectangle goes straight in.*

**At the slots.** A 1.17 m circle fits in no slot: the boxes beside B and E are 0.55 m from the slot centres, and every rack already left closes in on the next slots. So stage 1 drops each rack at **the reachable point closest to its slot** where the circle fits (`PointPlanner.nearest_free`: the free area the robot is in, from the distance map, nearest pixel to the slot). The rack lands off target, and further each time as the zone fills up: 0.73 m for the first one, up to 2.26 m (section 11). That is the honest price of inflating: the model is safe, but it cannot place a rack anywhere tight.

## 7. Stage 2: the real shapes

### State and motion

With the real shape, heading matters: a 2 × 0.84 m rack fits through a gap lengthwise and not crosswise. So the state is **SE2**, (x, y, yaw), of the robot's turning centre. Since the robot turns in place exactly, I kept the motion simple: between two poses it

1. turns in place to face along the segment (or away from it, to reverse, whichever turn is smaller),
2. drives straight,
3. turns in place to the next pose's heading.

Without curves the shortest path between obstacles is a polyline, so "straight lines at any angle" loses no length, and it is easy to follow exactly. Curves would only save the stops at the corners (time, not distance).

### The OMPL pieces

| Piece | Here |
|---|---|
| State space | `SE2StateSpace`, bounded by the map |
| State validity | the footprint (robot, or rack while loaded) clear on the right grid layer |
| Motion validator | custom: the turn, the drive and the turn above. The drive sweeps a longer rectangle, checked at once; turns are checked every 4 cm of the far corner's arc, or at once if the whole circle is clear. A loaded turn in place sweeps a 1.09 m radius circle, so it only happens in the open |
| Objective | length + 0.3 m per radian turned (every turn is a stop), with the straight-line distance as the heuristic |
| Planner | InformedRRT* for 2 s, then my own shortcut (drop corners while the cost does not grow) and a refinement that nudges each corner in steps from 0.4 m down to 2 cm while the cost drops |

OMPL's own `PathSimplifier` was not usable: it interpolates the yaw between poses, which does not mean anything with turn–drive–turn.

**Choosing the planner.** Same query, 5 runs of 2 s each, cost of the empty path from the spawn to under the rack (min–max):

| Planner | Rack 0 | Rack 2 | Rack 5 |
|---|---|---|---|
| RRTstar | 5.11–5.26 | 5.38–5.81 | 10.23–10.89 |
| **InformedRRTstar** | **4.71–4.83** | **5.37–5.38** | **10.23–10.65** |
| BITstar | 4.71–4.77 | 5.36–6.59 | 10.24–10.90 |
| ABITstar | 4.70–5.27 | 5.37–6.59 | 10.21–11.15 |

The first comparison was worse for every planner, because of two bugs: goal headings of 180° and 270° were outside OMPL's yaw range and silently skipped, and the informed planners had no cost-to-go heuristic (OMPL only warns). Before fixing them, RRT* alone spread 4.86–5.87 m on rack 0.

### Details that mattered

- **The turning centre.** The first full run lifted the rack with the platform 4.5 cm off its centre and ended 7 cm from home: every turn in place moved the odometry point round a 5 cm circle. Planning and control now use the turning centre as the robot's position, and the goal under a rack is placed so the platform (2 cm behind the odometry point) ends centred: **3–13 mm** off since.
- **Racks are picked up lengthwise.** A rack held crosswise could only move sideways out of the drop zone, into its neighbours.
- **Into a slot.** The slots are 0.26–0.61 m apart once some are full: an easy straight move to check, but random samples almost never land in line with it. In 2 s RRT* found the way into only **2 of the 6** slots. So the drop plans to a pose 2.2 m out, in line with the slot, and the last move is the straight one in (checked like any other move): **6 of 6**.

## 8. Stage 3: the Ackermann robot

### Reeds-Shepp in OMPL

A car-like robot moves on arcs no tighter than its turning radius, forwards or backwards. **Reeds-Shepp** curves are the shortest such paths in free space, and OMPL has them as a state space: the distance between two states is the Reeds-Shepp length and interpolating follows the curve. So stage 3 needs very little:

| Piece | Here |
|---|---|
| State space | `ReedsSheppStateSpace(1.1)`, poses of the **rear axle**, where the turning radius is measured |
| State validity | the same footprint check, the robot (or rack) placed 0.244 m ahead of the axle |
| Motion validator | OMPL's own, states every 2 cm along the curve |
| Objective, planner | path length, RRT* for 3 s, `PathSimplifier` |

### Narrow passages

The robot has to go **under the rack by its short side**: 0.53 m of robot between legs 0.76 m apart, and on the map the 4 cm legs are 1–3 px blobs. With a 5 cm margin RRT* found no path to racks 2, 3 and 5 in 3 s; with 3 cm it found all six, but that leaves the controller almost no room. This is the textbook narrow passage: easy to check, almost never sampled.

The fix is to plan, with the normal margin, to a pose **2.5 m out in line with the goal** and drive the rest as one straight segment, checked with a 2 cm margin. The same is done into the drop slots, and after a putdown the robot first drives 2.5 m straight out (forwards or backwards, whichever gives the shorter path) before planning on. With that every rack and slot has a clear way in.

![Stage 3 paths](images/p4/stage3_paths.png)

*From a 6-rack run. Red: out of slot B, a Reeds-Shepp path, and in under rack 1 reversing (purple). Orange: rack 1 carried to slot C1.*

### Following, and what it took

The controller is P3's, ported (section 9). Each step below came from a failed or sloppy run in the sim, in this order:

| Run | Symptom | Cause | Fix |
|---|---|---|---|
| 1 | Under the rack 7 cm to the side, both corrections failed, the rack pushed 7 cm | At 0.5 m/s the steering lag is ~25 cm of travel: the robot left the last arc 4–6° off, and P3's gains settle over ~1.5 m | Last 2 m of a path at 0.2 m/s with stiffer gains, straight part 1.8 → 2.5 m. Then **0.5 cm** off |
| 2 | Rack left 8–17 cm from where the robot thinks | Leaving a rack backwards, the wheels were still turned from the previous piece (steering takes ~2 s backwards): the first 20–40 cm were an arc and a wheel dragged a leg | Wheels set standing before **every** piece, straight ones too. Then within 1 mm |
| 3 | Home 21 cm and 15.6° off | Planned at 0.9 m radius with full lock at 0.83: on the tight arcs nothing was left to correct with | Plan at **1.1 m**, ~20 % of the steering kept for corrections. Then 2–3 cm |

## 9. Following the paths

**Stages 1 and 2** (`controller.py`): the path becomes a list of commands, *turn to a heading* and *drive straight to a point (forwards or backwards)*. Turning: the turn rate is proportional to the heading error and capped so it can still stop in time. Driving: speed capped to stop at the end (v² = 2ad) and lowered while the heading is off; steering corrects the heading error and the sideways distance to the line (same law backwards). Every command goes through a ramp, with the loaded limits while carrying. With exact odometry and exact actuators no calibration was needed.

**Stage 3** (`controller_ackermann.py`), P3's follower with what this robot does not need taken out and what the rack needs added:

- the path is cut where the gear changes; each piece is followed to its end, then the robot stops
- before every piece the wheels are set while standing still (full lock if it starts on a tight arc, straight otherwise)
- rear wheel feedback steering: the path's curvature read a little ahead (the steering lag), plus corrections of the sideways and heading errors
- the last metre is measured along the final direction, so it stops on the spot
- no speed or curvature calibration (P3's car needed ×0.642 and ×1.15; this one does not), no bumper check (no sensors), the ramp, and the slow, stiffer last 2 m

## 10. Problems found

| Symptom | Cause | Fix |
|---|---|---|
| Sideways commands do nothing | The "holonomic" robot is a differential drive | Plan with turns in place (section 4) |
| GUI robot marker off the path | The GUI's own map formula is 18 cm off | None needed: the map transform was checked against the legs (section 3) |
| Rack slides off position when stopping | Plugins reach any speed in < 0.1 s; the rack only rides by friction | Ramps, loaded limits (section 5) |
| Platform 4.5 cm off the rack, 7 cm off home | Turns in place move the odometry point | Plan and control the turning centre (section 7) |
| Planner results spread a lot | Goal yaws ≥ 180° skipped; no cost-to-go heuristic | Wrap the yaws, add the heuristic, InformedRRT* (section 7) |
| Stage 1 cannot reach any slot loaded | 1.17 m circle | Drop at the closest reachable point (section 6) |
| Stage 2: no way into 4 of 6 slots | Narrow passage for sampling | Plan to a pose in line, then straight in (section 7) |
| Stage 3: no path under 3 racks | Narrow passage (0.53 m robot, 0.76 m between legs) | Pose in line 2.5 m out + straight segment (section 8) |
| Stage 3: 7 cm off, rack dragged, home 21 cm off | Steering lag, wheels left turned, no steering margin | Slow approach, wheels set before every piece, plan at 1.1 m (section 8) |

## 11. Results

Each stage run once in Unibotics' Warehouse 1 from the spawn, moving all six racks in one go (`STAGE = 1, 2, 3`), and the racks' final positions read from Gazebo:

| Stage | Racks moved | Rack off its slot (Gazebo) | Platform off the rack centre at lift | Parked | Sim time |
|---|---|---|---|---|---|
| 1 · point, inflated | 6 / 6 | 0.73, 1.37, 1.63, 2.26, 1.28, 1.93 m (by design) | 1.7–1.9 cm | 1.6 cm | 443 s |
| 2 · real shapes | 6 / 6 | about 1 cm each | 0.5–1.3 cm | 2.1 cm | 392 s |
| 3 · Ackermann | 6 / 6 | 1–6 cm, < 1° | 0.5–4.6 cm | 7.1 cm, 4.1° | 549 s |

Stage 1 does what the model allows: every rack is moved, none where it should be. Stage 2 puts every rack in its slot to the centimetre. Stage 3 does too, more slowly: it cannot turn in place, so every rack costs a straight way out, a Reeds-Shepp path with a few gear changes, a slow straight way in and a stop to set the wheels before every piece.

Full video: [https://youtu.be/CbE24hnrHoU](https://youtu.be/CbE24hnrHoU)

## 12. Limitations and future work

- **No sensors.** Neither robot has anything but odometry, so anything not on the map (a rack someone moved, a person) is invisible. The code trusts the map and its own record of where it left each rack.
- **The rack lands a few cm from where the robot thinks** after a putdown with the holonomic robot (about 3.5 cm, along its heading): lifting and lowering on its 2.4° tilted platform. Within the planning margin, and only the next plans use it.
- **Stage 1 paths wiggle.** Plain RRT* and OMPL's simplifier leave extra corners; that is part of the baseline, but they cost time.
- **The pickup heading is chosen by the empty plan alone**, not together with the loaded one. Planning both at once could shorten the total.
- **Slow.** 6.5–9 minutes of simulation for six racks: stops at every corner (stages 1-2), ramps, the slow ways in (stage 3). Curves at the corners (quarter circles) in stage 2 would save the stops.
- **The drop zone was measured by hand** in Gazebo; the floor squares are not on the map.
