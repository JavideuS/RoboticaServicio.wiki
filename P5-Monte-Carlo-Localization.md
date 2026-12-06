# P5 · Monte Carlo Localization

| | |
|---|---|
| **Exercise** | [Montecarlo Laser Loc](https://jderobot.github.io/RoboticsAcademy/exercises/MobileRobots/montecarlo_laser_loc/), Robotics Academy |
| **Topics** | Particle filter, AMCL, odometry motion model, likelihood field, roulette resampling, KLD sampling, kidnapped robot |
| **Code** | [`p5/`](https://github.com/JavideuS/RoboticaServicio/tree/main/p5) |
| **Status** | Finished |

**Related articles:** [[Main page|Blog-Robotica-de-Servicio]] · [[P1 · Localized Vacuum Cleaner|P1-Localized-Vacuum-Cleaner]] (same house, map, BSA coverage and follower)

## Contents

1. [Goal](#1-goal)
2. [Pipeline](#2-pipeline)
3. [What the robot has](#3-what-the-robot-has)
4. [The particle filter](#4-the-particle-filter)
5. [Motion model](#5-motion-model)
6. [Observation model: the likelihood field](#6-observation-model-the-likelihood-field)
7. [Resampling: the roulette](#7-resampling-the-roulette)
8. [The estimate](#8-the-estimate)
9. [Adaptive: KLD sampling and random particles](#9-adaptive-kld-sampling-and-random-particles)
10. [Population reset](#10-population-reset)
11. [Localize, then clean](#11-localize-then-clean)
12. [Tuning](#12-tuning)
13. [Problems found](#13-problems-found)
14. [Results](#14-results)
15. [Limitations and future work](#15-limitations-and-future-work)

---

## 1. Goal

The same house and vacuum robot as P1, but this time **there is no ground truth**: the robot only has **noisy odometry** and a **laser**, plus the map of the house. It has to find out where it is by itself with a particle filter. The statement asks for **AMCL** (Adaptive Monte Carlo Localization) with:

- an **observation model** for the laser,
- a **motion model** from the odometry increments,
- **roulette** resampling,
- a **population reset** when the robot is very lost.

Once localized, the robot does what P1 did: it cleans the house with the BSA coverage plan, now driving on its own estimate.

![The filter converging](images/p5/convergence.png)

*Blue: particles; red: the true robot; green: the estimate. At the start the particles cover the whole house with random headings. After a few updates only the places where the scan looks right are left, a few clusters. By update 35 one cluster is left, on the robot, with 301 particles.*

## 2. Pipeline

| File | What it does |
|---|---|
| `mcl.py` | The filter: motion model, likelihood field, roulette, KLD, clusters, estimate, reset. Pure numpy, no ROS |
| `code.py` | The mission: wander until localized, then clean; back to wandering if lost |
| `sensors.py` | Noisy odometry and laser, read from ROS with a queue of 1 (P1's) |
| `house.py` | The map's world ↔ pixel transform (from P1's registration) and the robot's size |
| `house_map.py` | The map itself, as a png inside a `.py` file (section 13) |
| `bsa_planner.py`, `follower.py` | P1's coverage planner and path follower, unchanged except a `resume()` |

```
            ┌────────── lost (cluster spread out) or population reset ──────────┐
            ▼                                                                    │
 localize: wander with the laser ──► localized? ──► clean: BSA plan, follow it on the estimate ──► done
           (the filter runs all the time)          (the first time plans; later, resumes the same waypoint)
```

## 3. What the robot has

| | Measured / read from the sim |
|---|---|
| Odometry | `/vacuum_cleaner/odom_noisy`, from Gazebo's `NoisyOdometryPlugin`: noise on every increment, σ = α·√increment with α₁…α₄ = 0.01, 0.01, 0.005, 0.005 |
| Laser | 180 beams from −90° to +90°, 0.08–10 m, 20 Hz, **0.139 m ahead of the robot's centre**, no noise set |
| Ground truth | `/vacuum_cleaner/odom` still exists. The solution never reads it; I only used it to measure the error while testing |
| Map | the same house as P1, about 1 cm per pixel. I use P1's corrected map and transform (P1, section 3) |

Over 200 s of driving, the noisy odometry alone ended **0.1–0.6 m off** in my tests. Not much, but it never comes back, and it knows nothing about where the robot *started*: that is what the filter is for.

## 4. The particle filter

A **particle** is a guess of the robot's pose, (x, y, yaw). The filter keeps thousands of them, and every time the robot has moved enough (0.25 m or 0.2 rad, AMCL's defaults) it runs one update:

1. **Move** every particle by what the odometry says the robot did, with some noise, since the odometry is not exact (section 5).
2. **Weigh** every particle by how well the laser scan fits the map *if the robot were there* (section 6).
3. **Resample**: draw a new set of particles from the old one, each with a chance proportional to its weight. Good guesses get copied, bad ones disappear (section 7).
4. **Estimate**: the pose is the mean of the heaviest cluster (section 8).
5. **Reset** if the estimate is confident but the scan does not fit the map from there (section 10).

At the start nothing is known, so the particles are spread **uniformly over the free floor, with random headings** (5000 of them). After each update they gather where the scan looks right. With a house this symmetric, for a while there are several such places (figure above). As the robot moves and sees more, all but one die out.

I followed **ROS 2's AMCL** (`nav2_amcl`) as the reference: the same models, the same defaults, the same tricks, ported to numpy.

## 5. Motion model

The odometry change between two updates is split into three movements: **turn** towards where the robot went (rot1), **drive straight** (trans), **turn** to the final heading (rot2). Each particle does the same three movements in its own frame, each with Gaussian noise:

```
σ(rot1) = √(α1·rot1² + α2·trans²)        rotation noise: from turning (α1) and from driving (α2)
σ(trans) = √(α3·trans² + α4·(rot1² + rot2²))   translation noise: from driving (α3) and from turning (α4)
```

Two details from AMCL: when the robot turns in place there is no direction to "turn towards", so rot1 = 0; and driving backwards counts like forwards for the noise (otherwise rot1 would be ~180° and the noise huge).

The α values are the most important tuning of the whole filter (section 12). AMCL's default is **0.2 for all four**. The final values are **α1 = 0.2, α2 = α3 = α4 = 0.05**.

## 6. Observation model: the likelihood field

### The idea

For each particle, put the laser where it would be (0.139 m ahead of the particle) and project the beam endpoints onto the map. If the particle is right, the endpoints land **on walls**. The likelihood field model scores each endpoint by **its distance to the nearest wall**: close means likely. The distance to the nearest wall is computed once for every pixel of the map (a distance transform), so scoring a beam is a table lookup:

```
p(beam) = z_hit · exp(−d² / 2σ²) + z_rand / range_max          d: distance from the endpoint to the nearest wall
weight  = 1 + Σ p(beam)³                                        AMCL's combination, over the beams
```

| Setting | Value | Note |
|---|---|---|
| z_hit, z_rand | 0.5, 0.5 | "the beam hit a wall" vs "random reading" |
| σ_hit | 0.2 m | how far off an endpoint can be and still count |
| max distance | 2 m | distances are capped here (`laser_likelihood_max_dist`) |
| beams used | 60 of 180 | evenly spaced |

Readings at max range (nothing hit) are skipped, and readings below the minimum range count as max range, both as AMCL does.

The **sum of cubes** instead of the product of the beam probabilities is an AMCL hack: with a product, one beam hitting something not on the map (a chair leg, a person) would kill a correct particle.

Compared with the beam model (which simulates every beam by ray casting), the likelihood field ignores what lies *between* the robot and the endpoint, so it can be fooled by a scan going "through" a wall. In exchange it is smooth, robust to small errors and very cheap: about 5000 particles × 60 beams per update is one numpy lookup.

### Which pixels are walls

The first version used every black pixel as a wall. Particles then **drifted outside the house**: our map is **solid black outside** the walls, so a particle out there finds every endpoint "on a wall" and wins. ROS maps don't have this problem, since the outside is *unknown* there, not occupied. Fix: a wall is a black pixel **touching free floor**, the surfaces the laser can actually hit.

![Likelihood field](images/p5/likelihood_field.png)

*Distance to the nearest wall. Left: every black pixel a wall, so all the outside is at distance 0, a perfect fit for any scan. Right: only the black pixels touching the floor are walls.*

## 7. Resampling: the roulette

Resampling draws the new particle set from the old one. Lay the particles on a wheel, each taking a slice as wide as its weight, and spin:

- **Roulette** (multinomial, AMCL's): one independent spin per new particle. A particle with weight *w* is copied *w·n* times **on average**, but by chance more or fewer.
- **Low variance** (systematic): one spin of *n* equally spaced pointers. Each particle is copied *w·n* times give or take one, so less diversity is lost by chance.

The statement asks for the roulette, and it is the default. Low variance is kept as an option (`Filter.resampler`) to compare. Each spin is a binary search on the cumulative weights, all of them vectorized.

The roulette's randomness showed up in testing: with a fixed 2000 particles, one test run out of eight **locked on a place 5 m away**. The right place's particles had been lost by chance early on. Sections 9 and 10 are what handles that.

## 8. The estimate

The particles are put in bins of **0.5 m × 0.5 m × 10°**, and touching bins (the 26 neighbours) form a **cluster**, like AMCL's kd-tree clusters. The estimate is the weighted mean of the **heaviest cluster** (heading averaged as a vector), not of all the particles: with two hypotheses, the mean of everything would be a pose between them, in neither. One change from AMCL: the heading bins wrap around at ±180°, where AMCL splits a cluster in two.

The cluster's weight and its spread (standard deviation along its widest axis) say how sure the filter is. `code.py` uses them to decide when it is localized (section 11).

The filter only updates every 0.25 m. In between, the pose given to the controller is **the estimate plus the odometry since the last update** (`pose_now`), so it is fresh at 20 Hz.

## 9. Adaptive: KLD sampling and random particles

AMCL's "adaptive" is two things.

### KLD sampling: as many particles as needed

While the particles are spread over the house, many are needed. Once they are one tight cluster, a few hundred do the same job. **KLD sampling** picks the count on every resample. New particles are drawn one by one, counting how many **bins** (the same 0.5 m × 0.5 m × 10°) they fall in. Drawing stops when the count reaches

```
n(k) = (k − 1) / (2ε) · (1 − 2/(9(k−1)) + √(2/(9(k−1))) · z)³        k: bins occupied so far
```

which guarantees, with probability given by z, that the particle set is within ε (Kullback-Leibler distance) of the true distribution. Spread over the house → many bins → up to `max_particles`; one tight cluster → few bins → down to `min_particles`. Vectorized, all candidates are drawn at once and the first *n* that pass the limit are kept, the same as AMCL's loop.

| | Value | Note |
|---|---|---|
| ε (`pf_err`) | 0.05 | AMCL's |
| z (`pf_z`) | 0.99 | AMCL uses 0.99 as z directly; Fox's paper means the normal quantile *for* 99 %, which would be 2.33. I kept AMCL's |
| min particles | 300 | AMCL: 500 (section 12) |
| max particles | 5000 | AMCL: 2000; also the count at the start |

Over 8 test runs: a fixed 2000 particles localized 7/8 (the wrong lock of section 7), KLD with 500–2000 also 7/8, **KLD with 500–5000: 8/8**.
More particles at the start (when the house is uncertain), fewer later. About **4 ms per update** once localized.

### Random particles (augmented MCL)

AMCL keeps two running averages of the mean particle weight, a slow one (α = 0.001) and a fast one (α = 0.1). When the recent weights drop below the usual (fast < slow), each new particle has a chance `1 − fast/slow` of being **random, anywhere on the map**, so the filter can find the robot somewhere else. AMCL ships with it off; Nav2's docs suggest 0.001 / 0.1, and I turned it on.

It was not enough. In the wrong-lock run the averages never dropped, since the wrong place fit "as well as usual". After a kidnapping (section 10) the random particles alone took **83 s** to find the robot. That is why the population reset exists.

## 10. Population reset

The statement asks to reset the population when the robot is very lost: throw all particles away and spread them over the map again, as at the start. AMCL has no such thing. The hard part is **knowing** it is very lost.

### An absolute measure: does the scan fit the map?

The particle weights cannot tell: they are **relative**. In a wrong place the best particle is the best of a bad bunch, and after normalizing it gets weight 1 all the same. So I added an absolute check: from the estimate, **the fraction of beam endpoints within 0.30 m of a wall**.

![Scan fit](images/p5/scan_fit.png)

*The same scan drawn from the right pose (every endpoint on a wall) and from a pose 1.3 m and 25° off (17 %). Green: endpoint within 0.30 m of a wall.*

The 0.30 m was measured in the sim; a tighter 0.10 m gave false resets there. With the reset switched off, 2 normal runs and 2 kidnappings, averaged over 15 updates: **right estimates never went below 83 %, wrong ones never above 60 %**.

### Two checks

The reset is **armed** once the filter has been localized since the last reset (a cluster tighter than 0.5 m). Before that the particles are spread out anyway, so there is nothing to reset. Then:

| Check | Catches | Rule |
|---|---|---|
| fast | **kidnapped**: suddenly nothing fits | mean fit over the last **5** updates < **40 %** |
| slow | **locked on a wrong place** that partly looks like the right one | mean fit over the last **15** updates **with a tight cluster** < **72 %** |

Getting the details right took three tries, all in the sim:

1. **Both checks only while the cluster is tight.** No false resets, but after a kidnapping the cluster did not stay tight: it **diffused** to 0.5–1.0 m while only 7–30 % of the beams fit. The check never ran, and recovery was left to the random particles: 83 s.
2. **Both checks always, once armed.** Kidnaps caught 1 s after the teleport, but **false resets with the estimate only 0.2 m off**: when a correct cluster widens for a moment its mean is poorer, and 15 updates of that pulled the slow average down.
3. **Fast always, slow only on tight updates** (the final one). Checked against 15 recorded sim runs: **no reset with the estimate less than 1.5 m off**, kidnaps caught within 1–5 s in most runs.

After a reset, `code.py` goes back to wandering until localized again, and then **resumes the cleaning plan at the same waypoint**.

## 11. Localize, then clean

**Wandering** needs no pose: drive forwards at 0.3 m/s; when something is closer than 0.25 m in front of the body, turn in place towards the side with more room (sum of the ranges on each side) until clear, plus a random 0.3–1.2 s so it doesn't ping-pong in corners; nudge away from things brushing the sides.

**Localized** = the heaviest cluster has **std < 0.35 m and more than 60 % of the weight, for 3 updates in a row**. The first value was 0.25 m, which in early tests separated right from wrong clusters (wrong ones were all > 0.31). In the sim the right cluster often hovered around 0.3 m, and the robot kept wandering with a correct estimate: median 38 s to localize, and 3 of 15 runs never did. At 0.35 m: median 29 s, all localized, none wrong, and a wrong one would be caught by the reset anyway.

**Lost** = std > 0.8 m for 5 updates. Then the robot wanders again too.

**Cleaning** is P1's: BSA plan from the estimated position, then P1's follower on `pose_now`. The cleaned percentage is the robot's body swept along the **estimated** path, over the free floor, printed every 10 s like P1. The part driven while wandering is kept as odometry and placed on the map once localized (odometry is good over a short stretch).

### The GUI

The exercise's GUI only draws the map, the real robot, our estimate and **particles**: there is no image panel, so P1's minimap of the cleaned area could not be shown, and no text either (the frontend renders nothing else). Particles are drawn as blue dots whose **opacity is the 4th value** sent, not a weight. I send 0.3, and at most 1000 particles (a random subset) to keep the browser light.

## 12. Tuning

With everything working, the filter still kept **~550–600 particles** once localized, and never got near `min_particles`. Lowering the floor alone did nothing: KLD itself asked for ~520. The reason was the motion noise. AMCL's α = 0.2 means, for a 0.25 m step, a translation noise of √0.2 · 0.25 ≈ **11 cm**, while this sim's odometry is off by about **2.5 mm** per step. The particles are spread far more than needed, the cluster stays ~0.3 m wide over several 10° bins, and KLD pays for that spread.

| Motion noise α1, α2, α3, α4 | min | Particles once localized | Error (median) | Resets in normal runs |
|---|---|---|---|---|
| 0.2, 0.2, 0.2, 0.2 (AMCL) | 500 | 545–611 | 5–7 cm | 0 of 11 |
| 0.05, 0.05, 0.05, 0.05 | 300 | 301 | 4–5.5 cm | **2 of 3** |
| 0.05, 0.05, 0.05, 0.05 | 100 | 144–192 | 3.5 cm | 1 of 2 |
| **0.2, 0.05, 0.05, 0.05** | **300** | **301** | **2.6–3.8 cm** | **0 of 3** (+ 2 kidnaps caught) |
| 0.2, 0.05, 0.05, 0.05 | 100 | 192–251 | 3.7–4.5 cm | 0 of 3 (1 correct, 1.6 m off) |

With all four at 0.05, **3 of 5 normal runs needed a reset**. In the two I inspected, the robot was turning in place: the heading estimate drifted step by step (7° → 11° → 18° → 28° → 65°) while the cluster stayed very tight (0.11 m), until the reset fired. When the sim robot spins on the spot its **wheels slip**, and the odometry gets the turn wrong by much more than the plugin's noise. With low rotation noise the particles cannot explore enough headings to follow. Keeping **α1 (rotation noise from rotation) at 0.2** and lowering the other three fixed it.

![Sim run, before and after tuning](images/p5/sim_run.png)

*The same start in the sim with AMCL's motion noise (orange) and the tuned one (blue). Once localized: lower error, and the particle count sits at the 300 floor instead of 500–1500.*

The lesson: **AMCL's defaults are generic, and the motion noise matters most**. Too high wastes particles and accuracy; too low breaks as soon as the real robot does something the model does not expect. And only the real sim shows where "too low" starts.

## 13. Problems found

| Symptom | Cause | Fix |
|---|---|---|
| Particles drift outside the house | Map solid black outside: every black pixel was a "wall" | Walls = black pixels touching the floor (section 6) |
| The map from `WebGUI.getMap` doesn't match the house | The container ships an **older map** (44 000 pixels differ from the corrected one); also `plt.imread` gives floats 0–1 | The corrected map embedded as a png in `house_map.py`: one more `.py` to upload, no image file |
| Particles invisible on the page | The GUI uses the 4th value as opacity; weights (~1/2000) were sent | Send a fixed opacity (0.3) |
| Wrong lock 5 m away, random particles never fire | Roulette loses the right particles by chance; weights are relative | KLD with 5000 at the start (section 9), population reset (section 10) |
| `code.py` crashed right after a reset | `reset()` cleared the last scan, the next fit check read `None` | Keep the scan and fit across a reset |
| Kidnap not detected | The cluster diffuses instead of staying tight | Fast check runs whenever armed (section 10) |
| False resets 0.2 m off | Slow check averaged moments with a wide cluster | Slow check on tight updates only (section 10) |
| Robot wanders a long time with a right estimate | "Localized" at 0.25 m too strict in the sim | 0.35 m (section 11) |
| Heading lost while turning in place | Motion noise too low for wheel slip | α1 back to 0.2 (section 12) |

## 14. Results

### A full run

One full run in the sim with the final settings, from the default spawn, `code.py` unchanged. The error is measured against the ground truth the solution never reads.

| | P1 (ground truth) | P5 (particle filter) |
|---|---|---|
| Localized | (given) | after **18 s** of wandering |
| Plan | 129 waypoints | 129 waypoints, ~79 % coverage |
| Path completed | yes, ~600 s | yes, **627 s**, 6 waypoints skipped |
| Floor cleaned | 82.9 % | **77.3 %** by the code's own count (on the estimate), **76 %** swept by the real robot |
| Position error while cleaning | 0 | filter: median **3.3 cm**, 95 % under **8.9 cm**; one 10 s excursion up to 0.5 m that it corrected by itself |
| Heading error | 0 | median **3.0°**, 95 % under 8.4° |
| Particles | | **301** median, 343 at the 95th percentile |
| Resets | | none |

![Full run](images/p5/full_run.png)

*Red: where the robot really went; green dashed: where the filter said it was; light blue: the floor its body swept. The two paths overlap almost everywhere; the dashed detour at the bottom right is the 0.5 m excursion (t ≈ 300 s).*

The few points of coverage lost against P1 are the skipped waypoints and the centimetres of error: the follower drives on the estimate, so where it is a few cm off the strips don't quite meet.

### Kidnapping

![Kidnap](images/p5/kidnap.png)

*Sim, final settings. Localized at 16 s with 1–5 cm error; at ~103 s the robot is teleported about 5 m away. The fit drops and the population is reset 2 s later (5000 particles again). At 152 s the filter settles on a wrong place, which the slow check rejects right away; at 181 s it settles on the right one.*

| Run (sim, final settings) | Reset after the teleport | Localized right again after |
|---|---|---|
| kidnap 1 (to 3.0, 0.0) | 2 s | 75 s (one wrong lock rejected on the way) |
| kidnap 2 (to 4.0, 3.0) | 26 s | 47 s |

Relocalizing takes as long as global localization from scratch: the robot has to wander until it has seen enough of the house to tell similar rooms apart.

### The final numbers

| | |
|---|---|
| Time to localize from an unknown pose | 14–26 s in the sim (20–30 s on the page) |
| Position error once localized | median **3–4 cm**, 95 % under ~9–11 cm |
| Heading error | median **~3°** |
| Particles | 5000 at the start, **301** once localized (~330 at most) |
| Update time | ~4 ms once localized |
| False resets | none in the final runs, none < 1.5 m off in 15 recorded runs |

Full video: [https://youtu.be/aUB_TRCL6Xo](https://youtu.be/aUB_TRCL6Xo)

## 15. Limitations and future work

- **Similar rooms.** The house has several rooms that look alike to a 180° laser, so global localization (and relocalizing after a kidnap) sometimes takes a wrong turn first. The reset catches it, but it costs time. Wandering with a purpose (towards places that would tell hypotheses apart) would be faster than random.
- **The laser model.** The likelihood field ignores free space along each beam, and AMCL's sum of cubes is a heuristic. A beam model, or an endpoint model that also penalizes beams crossing walls, could separate similar places better. σ_hit and the number of beams were not tuned.
- **The reset thresholds were measured** on a handful of sim runs in this house. Another house or a real laser with noise would need them measured again. A per-beam tolerance that grows with range (heading errors move far endpoints more) would make the fit less sensitive to small heading errors.
- **Heading after turning in place** is the weak spot: wheel slip. A better motion model for turning in place, or a gyro, would allow less noise elsewhere.
- **The GUI** shows no text and no image, so the status (localized, cleaned %) only goes to the console.
