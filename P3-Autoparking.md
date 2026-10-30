# P3 · Autoparking

| | |
|---|---|
| **Exercise** | [Autoparking](https://jderobot.github.io/RoboticsAcademy/exercises/AutonomousCars/autoparking/), Robotics Academy |
| **Topics** | Ackermann kinematics, lidar and laser perception, rectangle fitting, Hybrid A* with Reeds-Shepp, path following |
| **Code** | [`p3/`](https://github.com/JavideuS/RoboticaServicio/tree/main/p3) |
| **Status** | Finished |

**Related articles:** [[Main page|Blog-Robotica-de-Servicio]] · [[P1 · Localized Vacuum Cleaner|P1-Localized-Vacuum-Cleaner]] and [[P2 · Rescue People|P2-Rescue-People]] (the same `HAL` delay, section 4)

## Contents

1. [Goal](#1-goal)
2. [Pipeline](#2-pipeline)
3. [Knowing the car](#3-knowing-the-car)
4. [Sensor delay, a third time](#4-sensor-delay-a-third-time)
5. [The lidar](#5-the-lidar)
6. [Finding the street](#6-finding-the-street)
7. [Mapping the row and finding a spot](#7-mapping-the-row-and-finding-a-spot)
8. [Planning: Hybrid A* with Reeds-Shepp](#8-planning-hybrid-a-with-reeds-shepp)
9. [Parallel parking as a fixed pattern](#9-parallel-parking-as-a-fixed-pattern)
10. [Following the path](#10-following-the-path)
11. [Visualization, and what it cost](#11-visualization-and-what-it-cost)
12. [Problems found](#12-problems-found)
13. [Results](#13-results)
14. [Limitations and future work](#14-limitations-and-future-work)

---

## 1. Goal

A car drives down a street with cars parked on its right, finds a free space it fits in and parks in it. The car has Ackermann steering and is commanded with a speed `V` and a turn rate `W`. It perceives with a **360° lidar** (or, for first tests, three lasers: front, right side and back), plus odometry. The space may be **parallel, perpendicular ("en batería") or angled**, the street may point in any direction in the world, and the car may start **crooked and at the wrong distance** from the row, so it has to work out the street's direction from its sensors first.

There are four worlds in Unibotics, all used here:

| Universe | Row | Sensor |
|---|---|---|
| Autopark_line | 5 cars parallel, an 8.6 m space | 3 lasers |
| Autopark_battery | 9 cars perpendicular, a 5.4 m space | 3 lasers |
| Autopark_sideways | 8 cars angled 20°, a 5.0 m space | 3 lasers |
| Autopark Lidar Line | the same street as Autopark_line | lidar |

The course later narrowed it down: perpendicular parking is not required, but parallel parking has to work in a space **between two cars, in the first position (only a car in front) and in the last (only a car behind)**, forcing those cases if no world has them. None does, so they were forced by removing parked cars from the line world (section 13). The perpendicular and angled worlds still work and are kept.

![Lidar run](images/p3/lidar_line.gif)

*A full run in the lidar world, 8× speed, top-down in the street's frame. Grey: what the car has mapped. Green: the plan. Blue: driven forward; orange: backward.*

## 2. Pipeline

| File | What it does |
|---|---|
| `car.py` | What the car knows about itself: size, sensor mounts, and how it really drives (measured) |
| `sensors.py` | Odometry, the three lasers or the lidar, read from ROS with queues of 1; each scan placed with the pose at its own timestamp |
| `scanner.py` | Street direction, map of the row, parked cars, parking type, the free space and the goal |
| `planner.py` | Hybrid A* with Reeds-Shepp shortcuts (simplifies motion planning and search space); the fixed parallel parking pattern |
| `controller.py` | Path follower: one gear at a time, wheels turned while stopped, rear wheel feedback steering |
| `view.py` | Map, goal and path drawn over the lidar cloud; a lighter GUI update |
| `code.py` | The mission, as a state machine |

```
look ──► align ──► scan ──────────► stop ──► plan ──► park ──► check ──► parked
street    straight   drive along,     spot      pattern    follow    inside the
direction into the   map the row,     confirmed (parallel)  one gear  spot? if not,
from the  lane, if   find a space               or search   at a time a correction
cars      needed                                (bays)                (twice at most)
```

Commands go through `HAL`; everything read comes from `sensors.py`. The same `code.py` runs in the four worlds: `sensors.py` uses the lidar when the car has one and the three lasers otherwise.

## 3. Knowing the car

Before any planning I measured how the car really moves and confirm information like laser position, steering limits and velocities.

### Size

From the car's mesh and URDF, in the frame of the odometry point (between the axles):

| | Value |
|---|---|
| Front bumper | 2.19 m ahead |
| Rear bumper | 2.43 m behind |
| Half width (mirrors included) | 1.01 m |
| Rear axle, the point the car turns about | 1.52 m behind |
| Wheelbase (real joints) | 2.84 m |

### Speed and turn rate

Gazebo's `AckermannSteering` plugin is configured with a 3.351 m wheelbase and 0.3425 m wheels, but the wheels collide as 0.22 m and the joints are 2.84 m apart. Measured on straight runs and steady circles:

| | Measured | Why |
|---|---|---|
| Real speed | **0.642 ×** the commanded `V` | 0.22 / 0.3425 |
| Real curvature | **1.15 ×** the commanded `W / V` | 3.351 / 2.84 (plus slip) |
| `W` | a yaw rate, forwards and backwards | |

`car.py` turns "drive at v m/s with curvature k" into `V` and `W` with these factors, so the rest of the code works in real units.

### The steering is slow, and works while stopped

The plugin moves the wheels with a proportional controller of gain 1, so they take about **3 s from lock to lock**. With `V = 0` and any non-zero `W` it still turns the wheels to full lock on that side. Both matter later: the controller turns the wheels while stopped before every piece of a path (section 10).

### It turns tighter to the left

The tightest circle the car holds at full lock, measured after the wheels had settled:

| | Left | Right |
|---|---|---|
| Forward | 0.122 1/m (8.2 m radius) | 0.098 1/m (10.2 m) |
| Backward | 0.104 1/m (9.6 m) | 0.084 1/m (11.9 m) |

That is a 25 % difference between sides. During the initial testing part I could realize that strangely the the car could steer better to left than to right.

**Why.** Reading the joints from Gazebo:

| At full lock | Left steering | Right steering | Wheel speeds (rad/s): front left / front right / back left / back right |
|---|---|---|---|
| Turning left | 0.308 rad | 0.268 rad | 2.71 / 3.13 / **1.94** / 3.13 |
| Turning right | −0.268 rad | −0.308 rad | 3.06 / 2.71 / 3.13 / 2.71 |

The steering angles are symmetric. The wheels are not free: the plugin drives each one at a speed worked out from its own (wrong) geometry, so they fight and slip. In left turns the **back left wheel only reaches 1.94 of the 2.71 rad/s it is given**, while the other three follow; a slow inside rear wheel pulls the car round, so left turns come out tighter. I did not find why only that wheel; its axle axis in the URDF is +x while the other three are −x, which is a suspect.

The planner uses the four numbers as they are, by gear and side (section 8).

## 4. Sensor delay

As in P1 and P2, I compared `HAL` with direct subscriptions while driving:

| | Through `HAL` |
|---|---|
| Pose | about 0.26 s old |
| Lasers | about 0.56 s old |

At 1.2 m/s that is 0.3–0.7 m of error, more than the margin around a parked car. The cause is the same as before: `HAL` spins its subscriptions in one thread that handles one callback and sleeps 1/30 s, so about 30 callbacks per second are shared between the odometry (50 Hz) and the sensors (20 Hz each), and the queues fill up.

Same fix: **`HAL` to command, my own subscribers to read**. `sensors.py` subscribes with queues of 1. On top of that, odometry runs at 50 Hz and the lasers at 20 Hz, so each scan is placed with the pose **interpolated at the scan's own timestamp** (a short history of poses is kept), not the newest one: at 1.5 m/s that is up to 7 cm.

## 5. The lidar

The lidar car has no lasers: a 3D lidar on the roof instead.

| | |
|---|---|
| Rays | 360 horizontal × 180 vertical, ±45° up and down |
| Range | 1.4–20 m, 20 Hz |
| Mount | 1.25 m behind the odometry point, 1.725 m up, turned −1.578 rad (not exactly −90°) |

Each cloud is flattened into the same thing the lasers give: hits in the car frame that the car could run into. Three things decided how.

**Our own car.** From the roof, the lidar sees our own bonnet, roof and boot: about 4,300 hits per cloud fall inside our outline. Hits within 0.1 m of our box are dropped.

**A pavement.** Behind the parked cars there is a 0.25–0.3 m high pavement and some lamp posts. The lasers, at 0.5 m, never saw it. With the lidar it showed up as a wall right behind the space, joined the parked cars into one long object, and left the planner no room.

**Only a slice.** With everything from 0.4 to 1.6 m kept, each parked car is seen from above: roof, bonnet, the far side in bits. The rectangle fit (section 7) then tilted every car by 1–4°, and the car parked 6° crooked. The faces in the map were straight to within 5 cm, so the map was right; the fit was not. The lasers worked because one plane gives only the **outline**. So the lidar map is a slice too, **0.4–0.8 m**, below the parked cars' bonnets: every car came out at 0° after that.

![Lidar slice](images/p3/lidar_slice.png)

*One cloud from inside the parking space, our own car removed. Top: everything from 0.25 m up: the neighbours' roofs and bonnets, and the pavement behind the space as a solid band. Bottom: the slice that is kept: the two bumpers that face us, and nothing behind.*

Two things the lidar adds over the lasers: it sees the whole space from before reaching it (section 9), and it sees the ground, up to the street's edge (although not used).

## 6. Finding the street

The car can start crooked and at the wrong distance from the row, and the world can be rotated. So the first thing it does, standing still for half a second, is work out where the street goes.

**The idea.** However the cars are parked, the edges they turn to the street lie on one line along it: the sides of parallel cars, the bumpers of perpendicular or angled ones. So each car on the right gets its rectangle (section 7), the edge whose outside faces the street (the one facing our left) gives its midpoint, and a line through those midpoints is the street. With fewer than two cars, our own heading is taken: a single car far ahead is seen only in part, and its edge came out 10° off, enough to drive the car diagonally into the row.

The row frame (u along the street, v to its left) is then laid along that line. If the car is more than 8° off it or too close to the row, it plans a path to a straight pose in its lane 8–16 m ahead, with the same planner, and follows it. Smaller offsets are left to the steering while scanning, which drifts into the lane aiming at a heading of at most 11°, so a long way to go does not make it cut in steeply and overshoot towards the cars.

| Lane | Distance to the parked cars |
|---|---|
| Parallel row | 0.6 m from their sides (where the parking pattern starts, section 9) |
| Bays | 3 m from their bumpers (room for the planner to swing in) |

Tested from crooked starts:

| World | Start | Measured | Aligning | Parked |
|---|---|---|---|---|
| parallel, lidar | −20°, 1.7 m closer to the row | −20°, from 3 cars | 1 move | yes |
| parallel, lidar | +15°, 2 m further out | +15°, from 4 cars | 4 moves | yes |
| parallel, lasers | +10°, 1 m closer | +10°, from 5 cars | 3 moves | yes |
| perpendicular, lidar | +25°, 1.5 m closer | +25°, from 5 cars | 1 move | yes |
| angled, lidar | −15°, 1 m further out | −15°, from 7 cars | 1 move | yes |

## 7. Mapping the row and finding a spot

### The map

Every hit is placed in the row frame and kept once per **5 cm cell**. Hits on the right closer than 0.5 m to one another are one object; objects smaller than 1 m (lamp posts) are dropped.

### Rectangle fitting

Each parked car gets the rectangle that best hugs what is seen of it: the **L-shape fit by closeness** (Zhang et al., 2017, *Efficient L-Shape Fitting for Vehicle Detection Using Laser Scanners*). For every angle from 0 to 90° in 1° steps, each point's distance to its nearest rectangle edge is measured, and the angle where the points sit closest to the edges (sum of 1/d, with d floored at 5 cm) wins. Only one or two faces of each car are seen, so only the rectangle's **direction** is trusted, and its street face.

### Which type of row

| Rule | Type |
|---|---|
| Faces tilted more than 10° from the street | angled |
| Otherwise, the faces seen are longer than 3.5 m | parallel (car sides) |
| Otherwise | perpendicular (bumpers) |

The tilt is the median of all the cars', so one badly seen car does not change it.

### The space

The first gap ahead of where the car started, between two neighbours, that fits our car (parallel: our length + 1.2 m; bays: our width + 0.8 m) and has nothing inside. Both neighbours must show at least 1.2 m of face: far cars are only seen in bits, and a gap between two bits is not a space.

**Only one neighbour.** The first or last space of a row has a car on one side only. Rather than a second kind of space, the row gets a **virtual car** one normal gap (8.6 m, the line world's) before its first car and after its last one, as long as the real one next to it, in line with its face. The same two-neighbour check then finds the space if that stretch is empty, and the planner gets the virtual car as a wall, so the pattern and everything after it are unchanged. A virtual end cannot be seen by passing it, so that space is confirmed where braking leaves the car at the pattern's start, as with the lidar.

When it is **confirmed** depends on the sensor:

- **Lasers**: once the side laser has passed the far end by 1 m. Before that the far end could just be hidden.
- **Lidar, parallel row**: it sees the whole space from before, so it is confirmed when braking (about 1.7 m) leaves the car right where the parking pattern starts. Nothing to back up.

### The goal

| Row | Goal for the odometry point |
|---|---|
| Parallel | Middle of the gap, heading along the street, our inner side 0.15 m behind the neighbours' faces |
| Perpendicular, angled | Middle of the gap, bumper in line with the neighbours', nose out (reversed in) or nose in; the planner picks |

### Walls nobody sees

The lasers are 0.5 m high and the lidar slice starts at 0.4 m, so the road's edge, kerbs and the pavement are not in the map. A planner that does not know about them happily drives through the back of a bay. A real street always has something there (a kerb, a wall, a pavement), so the planner gets four assumed walls:

- a **kerb** 0.4 m behind the deepest corner of the goal,
- the street's **other edge**, a 6.5 m lane from the row,
- **behind** the start, 6 m,
- **ahead**, past the far end of the car beyond the space (+0.5 m, its rounded end is seen short), or 1 m past our bumper.

## 8. Planning: Hybrid A* with Reeds-Shepp

### Why not write a planner from scratch

Once the scanner gives a map and a goal, parking is a solved problem: it is what Nav2's **Smac Hybrid-A\*** planner does. Nav2 and EasyNav are open source; Nav2's Smac planner and Regulated Pure Pursuit controller are Apache 2.0, so their design can be used with attribution. EasyNav (Apache 2.0) has no Hybrid A* or Reeds-Shepp. The Reeds-Shepp path words are ported from **PythonRobotics** (MIT). Both are credited in the files' headers; the code is rewritten in a smaller form, with this car's footprint and steering limits.

### The search

Over (x, y, heading) of the **rear axle**, the point the car turns about:

- **Motions**: 0.9 m forward or backward (about one heading bin at full lock), at full lock left or right, half lock, or straight. Full lock is not the same per side and gear (section 3), so every motion uses **85 %** of what the car holds there; the rest is margin for the controller.
- **Reeds-Shepp shortcuts** (analytic expansion): from time to time, and at every node once close, the Reeds-Shepp paths to the goal are tried; the first free one ends the search. Reeds-Shepp paths have one radius, so they are made for the four radii and kept only if every arc respects the limit of its gear and side.
- **Cost**: distance driven, with Smac's penalties for reversing and steering, one for changing steering side, and one of my own for every **change of gear**, which is what keeps manoeuvres short.
- **Heuristic**: the larger of the Reeds-Shepp length ignoring obstacles and the distance around obstacles ignoring the turning radius (Dijkstra on a 0.3 m grid), as Smac does.
- **Into a bay**: the search aims 1.5 m outside the bay and the path ends with a straight 1.5 m along it. Without that the car arrived up to 4° crooked.

| Setting | Value | What it does |
|---|---|---|
| `step` | 0.9 m | Length of each motion |
| `heading_bins` | 72 | 5° per bin |
| `xy_bin` | 0.3 m | Nodes closer than this, same heading bin, are the same |
| `lock_use` | 0.85 | Part of the measured full lock planned with |
| `margin` | 0.25 m | Kept from every hit (0.10 m for final corrections) |
| `reverse_penalty` | 1.1 | × distance driven backwards: normal when parking |
| `steer_penalty` | 1.05 | × distance driven with the wheels turned |
| `turn_change_penalty` | 0.3 m | Added when the steering changes side |
| `gear_penalty` | 4.0 m | Added at every change of gear |
| `heuristic_weight` | 1.2 | |
| `entry` | 1.5 m | Last straight into a bay |

### Collisions

A distance map (0.1 m) of the hits and the assumed walls. For each pose: if the centre of the car's box is clear by more than its half diagonal, it is free; if something is within half the width of its middle line, it is hit; only the rest get the full rectangle checked (outline every 0.1 m, inside every 0.5 m). These quick checks made the search about 2.5× faster.

### Time

Perpendicular and angled spaces take **1–20 s**. Parallel ones took **12–36 s** live, up to 80 s or failing in the tightest cases, which is what the next section is about.

## 9. Parallel parking as a fixed pattern

### The problem

With the search, parallel parking stopped for about 30 s and then did something odd: reverse 11 m, drive forward 11 m back to near where it stopped, and only then reverse into the space, in 6 moves.

Both come from the turning circle. With the planner's 85 % of full lock the circles are 9.6–14 m in radius (a normal car's is about 5 m). A single reverse S into the space would need about **13 m of length, and the space is 8.6 m**. So the car first has to point its nose out, about 28°, so that its rear aims into the space, and only then reverse in. Starting straight beside the row, it needs a run-up for that, hence the back-and-forth. And the search has to find such a tight sequence among many near-misses, hence the time.

### Two experiments

Offline, on a recorded map of the space:

- **Starting further out in the road**, to give the search more room: no faster (31–51 s) and no simpler (6–10 moves). The run-up exists to bring the car *closer* to the row before nosing out.
- **A human manoeuvre**: back up a little, nose out at full lock, reverse straight in, then alternate reverse-left / forward-right, each as far as it fits. Searched over the back-up distance, the nose-out angle and the reverse length:

| Passing the cars at | Steering | Moves | Depth short of the spot |
|---|---|---|---|
| 1.6 m (as before) | 85 % | 4 | 1.9 m |
| 1.6 m | 100 % | 4 | 1.6 m |
| 0.6 m | 85 % | 4 | 0.5–0.9 m |
| **0.6 m** | **100 %** | **4** | **0.19 m** |

Full lock and passing closer both shrink the run-up, and together the car gets in with 4 moves.

### Every parallel parking is the same moves

Seen from the space, parallel parking is always the same: stop beside, nose out, reverse in, straighten, nudge. Only where it starts depends on the space. So the best manoeuvre (finished with the search for the last 0.19 m) is stored in `planner.py` as a **fixed pattern**, written relative to the goal: 5 moves, 19 m.

![Pattern](images/p3/pattern.png)

*The pattern on the 8.6 m space, the path of the car's middle. Dashed boxes: the car at each change of gear.*

At run time:

1. **Lead-in.** A short Reeds-Shepp move takes the car exactly to the pattern's start. Starting the pattern from wherever the car stopped did not work: 1° of heading error swings the end of a 20 m manoeuvre into the rear car (23 of 60 test starts fitted). With the lead-in, 211 of 300.
2. **Slide.** If it hits something, the goal is moved along the space by up to ±0.6 m, nearest to the centre first. The space has about 2 m of slack at each end.
3. **Check.** Each try is one collision check of a few hundred poses: **3 ms**.
4. **Fallback.** If nothing fits, the search, as before.

The pattern was built at 0.3 m from every hit on four recorded scans overlaid, and is checked at 0.25 m, so it has 5 cm to spare. Built as the deepest possible, it had none, and a 2 cm difference between scans broke it.

| | Search | Pattern |
|---|---|---|
| Planning | 12–36 s | 0.02–0.04 s |
| Moves | 6, starting with an 11 m reverse | 5 (plus 1–2 short lead-in moves) |
| Distance | 30–38 m | 22–24 m |

It is built for this car and spaces like these: the 8.6 m space is about the smallest it fits (1.86 times the car's length). A shorter space falls back to the search.

## 10. Following the path

### Pure pursuit did not work

The first follower was pure pursuit. With this steering (3 s lock to lock), at a short lookahead it swung from lock to lock and drove **up to 1.1 m off the path**; at a long one it cut the corners of the bays.

### What does

- **One gear at a time.** The path is cut where the gear changes (as Nav2's Regulated Pure Pursuit does at cusps). Each piece is followed to its end, the car waits until it has stopped, then the next starts.
- **Wheels turned while stopped.** Before each piece the wheels are turned, standing, to the side the piece starts with, and the car waits 3 s. Otherwise the first metre or two of every arc is lost.
- **Steering: rear wheel feedback** (Samson; see Paden et al. 2016, *A Survey of Motion Planning and Control Techniques for Self-driving Urban Vehicles*), on the rear axle and in the direction of travel, so backwards is the same law. The path's curvature is read about **1 s ahead** (the steering lag), plus a correction of sideways and heading error, critically damped over about 4 m, much longer than the steering lag, so it does not swing.
- **Speed** (from Nav2 RPP): the gear's top speed, lowered to stop at the end of the piece (v² = 2·a·d), before the steering changes side (it lags, so slower is fewer metres off the path), and when something gets close to the bumper.

| Setting | Value |
|---|---|
| `speed`, `reverse_speed` | 0.8, 0.5 m/s |
| `turn_speed` | 0.3 m/s, within 1.5 m of a change of steering side |
| `decel` | 0.4 m/s² |
| `preview_time` | 1.0 s |
| `k_heading`, `k_side` | 0.5, 0.0625 (critically damped) |
| `bumper_stop`, `bumper_slow` | 0.1 m, 0.8 m |

If something unexpected blocks the car for 2 s, it plans again from where it is (three times at most).

### Inside the spot is enough

After the path, if the car is not within the tolerance it plans a correction from where it is (twice at most, 2 s of search each, 0.10 m from hits: with 0.15 m there was no room to shift against the kerb). The tolerance is "inside the spot", not the last centimetre:

| | Tolerance |
|---|---|
| Along | 0.25 m |
| Across | 0.25 m (our side at most 10 cm past the neighbours' faces) |
| Heading | 4° |

## 11. Visualization, and what it cost

In the lidar world the GUI shows the point cloud in 3D. `view.py` draws on top of it, in the lidar's own frame: the map (red), our outline at the goal (green) and the path (yellow), twice per second.

### The GUI took the CPU

In the browser, the lidar world planned "forever" and drove past the space. In lidar mode, every update unpacks the whole cloud point by point in pure Python and sends it to the browser, and starts again as soon as the browser answers:

| | One GUI update |
|---|---|
| Exercise's own | **450 ms**, 26,000 points, 2 MB |
| Numpy, every second point (`view.lighten()`) | **45 ms**, 13,000 points, 1 MB, at most 5 times per second |

With the stub doing the real GUI's work, the failure reproduced: the steering reacted late, the car reached its lane still pointing 9° at the row, and the "something ahead" check stopped it. `view.py` replaces the GUI's update with the numpy one in lidar mode only; the laser worlds keep theirs.

## 12. Problems found

| Symptom | Cause | Fix |
|---|---|---|
| Car drives 36 % slower than asked, turns 15 % tighter | Plugin's wheel radius and wheelbase are wrong | Measured factors in `car.py` (section 3) |
| Car cuts the corner of a bay | Planned with a full lock the car does not reach; steering lags | Measured lock per gear and side, 85 % of it; wheels turned while stopped |
| Left turns tighter than right | Back left wheel lags its commanded speed | Planned per side (section 3) |
| Pose and lasers 0.26–0.56 s old | `HAL` queues | Own subscribers, scans placed at their timestamp (section 4) |
| Planner drives through the back of a bay | Kerbs are below the sensors | Assumed walls (section 7) |
| Pure pursuit 1.1 m off the path | Slow steering | Rear wheel feedback with preview (section 10) |
| Parallel: 30 s of planning, back-and-forth | Turning circle vs space length | Fixed pattern (section 9) |
| Lidar world: endless planning in the browser | GUI update took the CPU | `view.lighten()` (section 11) |
| First/last position: no spot found; car drifts into the row | Spaces needed two neighbours; one far car gave a street 10° off | Virtual neighbour (section 7); street from two cars or more |
| First position: 30 s of search | One car seen from behind looked perpendicular, so the car kept the 3 m bay lane | The pattern's lead-in accepts starting up to 2.5 m out |

## 13. Results

One recorded run per universe with the final code (the figures below). The car starts at the exercise's spawn point each time.

| Universe | Planning | Moves | Final error (along / across / heading) |
|---|---|---|---|
| Autopark_line (lasers) | pattern, 0.03 s | 6, plus one correction | −0.04 / 0.21 m / 2.6° |
| Autopark_battery (lasers) | search, 12.1 s | 6 | −0.04 / −0.05 m / 1.2° |
| Autopark_sideways (lasers) | search, 0.9 s | 1 to align, then 4 | −0.05 / −0.01 m / 1.5° |
| Autopark Lidar Line | pattern, 0.05 s | 7 (2 of them the lead-in) | −0.04 / 0.19 m / 1.7° |

Errors are of the odometry point against the goal, in the goal's frame. Across, the parallel spots end about 0.2 m short of the goal's depth, which is still inside the spot (the goal is 0.15 m behind the neighbours' faces); the pattern's full-lock arcs are followed a little wide.

Whole runs, from the start to parked, measured with the real GUI's load in the same process (section 11) and nothing else running on the machine:

| Universe | Space confirmed | Parked |
|---|---|---|
| Autopark Lidar Line | 16–17 s | 88 s |
| Autopark_line (lasers) | 20 s | 84 s |
| Perpendicular, lidar | 25 s | 144 s |
| Angled, lidar | 21 s | 76 s |

Most of the time after the plan is the controller's: slow speeds near the cars and a 3 s stop at every change of gear to turn the wheels.

![Parallel, lasers](images/p3/run_line.png)
![Perpendicular, lasers](images/p3/run_battery.png)
![Angled, lasers](images/p3/run_sideways.png)
![Parallel, lidar](images/p3/run_lidar_line.png)

*Each run in the street's frame. Grey dots: the map. Dashed grey: the walls the planner assumes. Green: the plan (dotted: an alignment or correction plan). Dashed box: the goal; blue box: where the car ended.*

### First and last position

Forced by removing cars from the line world (`gz` remove service): for the last position the car at x = 14, so the space after the car at x = 0.5 has no car in front; for the first position the three cars behind x = 0.5, with the car starting 8 m further back, so the first space has no car behind. In both, the normal two-car space comes later and must not be the one chosen.

| Case | Sensor | Planning | Final error (along / across / heading) | Parked |
|---|---|---|---|---|
| First position (only a car in front) | lasers | pattern, 0.02 s | −0.04 / 0.24 m / 1.5° | 99 s |
| First position | lidar | pattern, 0.02 s | −0.04 / 0.22 m / 2.0°, one correction | 114 s |
| Last position (only a car behind) | lasers | pattern, 0.03 s | −0.04 / 0.18 m / 1.9° | 159 s |
| Last position | lidar | pattern, 0.02 s | −0.04 / 0.21 m / 1.4° | 88 s |
| Between two cars (unchanged world) | lasers | pattern, 0.02 s | −0.04 / 0.25 m / 1.8° | 82 s |

In every forced run the goal was in the intended space (within 0.15 m of its middle along the street), and the planner had the virtual car's four sides as walls.

![First position](images/p3/run_first_lidar.png)
![Last position](images/p3/run_last_lidar.png)

*The dashed box past the real car is the virtual one.*

Full video: [youtu.be/wbugVrRyzY0](https://youtu.be/wbugVrRyzY0)

## 14. Limitations and future work

- **Very sensitive to the state of the platform.** Most failures seen in Unibotics came from the simulator rather than the algorithm, above all after removing cars from the world to force the first and last positions. After a removal, or after several runs in a row, the lasers could stall and parked cars or obstacles were not detected: the car then saw no space, planned through a car it did not know about, or hit it. Restarting the platform and reloading the world fixed it every time, and the same cases parked once it was fresh. My guess is something cached in the simulator or the platform; I did not find the exact cause. The code does not check that the sensors are still alive: watching their timestamps and stopping when they freeze would turn these failures into a clear stop.
- **The pattern is for this car and spaces like these.** On a different car or a shorter space it does not fit and the slow search takes over. Building it again means re-running the offline search of section 9 on a recorded map of the new space.
- **Some moves are unnecessary.** The lead-in adds one or two short moves, and the bays' search sometimes adds a pair of nudges. Tuning, not a different method.
- **The walls behind and across the street are assumed**, not seen. The lidar sees the ground up to the street's edge, which could replace the assumed 6.5 m lane.
- **The street needs two parked cars** to be found: with fewer, our own heading is taken as the street.
- **The end of the road is not seen with the lasers.** The virtual car after the last one assumes the road goes on for another space; in these worlds it does, but a street that ends right after its last car would need the lidar's view of the ground.
