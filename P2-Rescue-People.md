# P2 · Rescue People (drone search)

| | |
|---|---|
| **Exercise** | [Rescue People](https://jderobot.github.io/RoboticsAcademy/exercises/Drones/rescue_people), Robotics Academy |
| **Topics** | GPS/UTM localization, coverage search (expanding square), rotated Haar face detection, battery and return to home |
| **Code** | [`p2/`](https://github.com/JavideuS/RoboticaServicio/tree/main/p2) |
| **Status** | Finished |

**Related articles:** [[Main page|Blog-Robotica-de-Servicio]] · [[P1 · Localized Vacuum Cleaner|P1-Localized-Vacuum-Cleaner]] (same sensor delay problem, section 7)

## Contents

1. [Goal](#1-goal)
2. [Pipeline](#2-pipeline)
3. [Localization: GPS to local metres](#3-localization-gps-to-local-metres)
4. [Control: the `Drone` class](#4-control-the-drone-class)
5. [Sensor delay, again](#5-sensor-delay-again)
6. [Search pattern](#6-search-pattern)
7. [Face detection](#7-face-detection)
8. [From faces to people](#8-from-faces-to-people)
9. [Frontal spotter](#9-frontal-spotter)
10. [Battery and return to the boat](#10-battery-and-return-to-the-boat)
11. [Speed](#11-speed)
12. [Visualization](#12-visualization)
13. [Problems found](#13-problems-found)
14. [Results](#14-results)
15. [Limitations and future work](#15-limitations-and-future-work)

---

## 1. Goal

A plane went down at sea. A drone starts from a boat, flies to the last known position (given as GPS, and only approximate), **sweeps the area systematically**, finds the people in the water with **Haar face detection** and reports where each one is so a rescue team can pick them up. The detector has to work whatever the orientation of the person, several faces can be in one image, and the same person must not be reported twice. On top of that, the drone has a **battery**: when it is low it leaves the search, goes back to the boat to charge and then continues where it stopped.

![Mission](images/p2/mission.gif)

*Top-down map of a full run (one frame per 2 s of sim time). Blue: flown while searching; grey: transit. Red dots are single detections, green circles the people they were averaged into. The white box is what the ventral camera sees.*

As in P1, most of the work went into the parts underneath: knowing where the drone really is, flying it precisely, and turning a face in an image into a position on the water. The search pattern itself ended up short once those were in place.

## 2. Pipeline

Each section of the exercise is one file:

| File | What it does |
|---|---|
| `coordinates.py` | GPS of the boat and the survivors → UTM → metres from the boat, and back for the report |
| `sensors.py` | Pose, velocity and both cameras read straight from ROS with queues of 1 (section 5) |
| `controller.py` | `Drone` class: state, takeoff/land, `go_to`, `turn_to`, nose-forward flight |
| `planner.py` | Search height, lane spacing, expanding square, and the search area from the spotter |
| `detector.py` | Haar over 18 rotations, pixel → water position, averaging detections into people, detection thread |
| `spotter.py` | Frontal camera on the way: what stands out from the sea and where |
| `battery.py` | Simulated battery in sim time, return threshold |
| `hud.py` | Battery, state and flight data drawn over the frontal camera |
| `trace.py` | Live top-down map (also saved as frames for the GIF) |
| `code.py` | The mission, as a state machine |

The mission:

```
          battery low                                   battery low
   ┌────────────────────────┐                ┌───────────────────────────┐
   │                        ▼                ▼                           │
transit ──► search ──────► home ──► charge ──► resume ──► search ──► ... ──► home ──► done
 spotter     faces          land     on the boat  back to where           all legs     report
 looks       recorded                until full   it left                 flown
 ahead
```

Commands go through `HAL`; all state (pose, images) comes from `sensors.py`.

## 3. Localization: GPS to local metres

The exercise gives two GPS points: the boat (40º16'48.2" N, 3º49'03.5" W) and the approximate position of the survivors (40º16'47.23" N, 3º49'01.78" W). The drone works in metres, from where it took off, which is the boat.

1. Both points to **UTM** with the `utm` package (zone 30T). UTM is in metres, east and north.
2. The survivors' UTM minus the boat's UTM is their position from the boat: **x = 40.34 m, y = −30.28 m**.
3. For the report, `local_to_gps` does the way back: boat UTM + local offset → latitude/longitude.

### Is anything moving?

No. The people and the boat are static models (two samples 5 s apart gave identical poses), and the waves are only a visual shader. What is uncertain is the GPS point itself: it is "approximate", and the people are 3.4–16 m from it. That uncertainty is handled by the search, not by adding noise here.

## 4. Control: the `Drone` class

`Drone` keeps the state and turns "go there" / "look there" into commands. `update()` is called once per tick and refreshes `x, y, z, yaw, speed, state`; the motion methods are steps that return `True` when done, like the path follower in P1.

```python
drone = Drone()
drone.takeoff(5.0)
while True:
    Frequency.tick(RATE)
    drone.update()
    if drone.go_to(40.34, -30.28):
        ...
```

### Nose forward, yaw as a rate

The drone first turns towards the target and then flies to it, so the frontal camera always looks where it is going. The choice between commanding yaw as an angle or as a rate was decided by the HAL wrapper:

- **Yaw as an angle only exists in `set_cmd_pos`**, which caps speed at 1 m/s and starts moving while still turning (the drone flies sideways at first).
- **Yaw as a rate comes with `set_cmd_mix`**: body velocities (forward, left), an absolute height and a yaw rate. The platform holds the height; we choose the speed.

So the class closes the yaw loop itself (rate proportional to the heading error), and callers still ask for angles (`turn_to(yaw)`, `look_at(x, y)`).

### `go_to`

```
speed = min(v_max, sqrt(2 · brake · d), k_v · d)       d: distance left
speed *= max(0, 1 − |heading error| / turn_start)       full speed only when aligned
```

- `sqrt(2·brake·d)` is the speed it can still brake from in the distance left: a drone does not stop when the command goes to zero.
- The velocity points at the target, not along the nose. Once aligned it is the same thing, and the small sideways part removes drift.
- Closer than 1.5 m the bearing jumps around, so it stops turning.
- "Reached" requires being within 0.3 m **and** slower than 0.3 m/s. The first version declared arrival at 2 m/s and overshot by 0.8 m.

| Setting | Value | What it does |
|---|---|---|
| `v_max` | 6.0 m/s | Top speed, used in transit (search uses 4 m/s, section 11) |
| `w_max` | 1.0 rad/s | Top yaw rate |
| `brake` | 0.8 m/s² | Deceleration counted on before the target |
| `k_v` | 0.8 (m/s)/m | Last metres |
| `k_yaw` | 1.0 | Yaw rate per rad of heading error |
| `turn_start` | 30° | Above this heading error, turn only |
| `yaw_free` | 1.5 m | Closer than this, stop turning |
| `reach_tol`, `reach_v` | 0.3 m, 0.3 m/s | Arrived |
| `z_tol`, `yaw_tol` | 0.3 m, 3° | Height and heading tolerances |

With `brake = 0.8` the drone needs v²/(2·0.8) = 22.5 m to stop from 6 m/s, so it only reaches full speed on legs longer than about 45 m (boat to search area). That is deliberate: the controller never plans a speed it cannot brake from.

Two things the platform does that are not in the exercise page:

- **The flying state is 3**, not 2.
- **`set_cmd_mix` rejects integer heights** ("Height is not a float or PoseStamped") and the drone just stays still. Every value is cast to `float` before being sent.

## 5. Sensor delay, again

In P1 the robot's pose through `HAL` was half a second old. I measured whether the drone has the same problem, and it is worse.

### What I measured

Flying at 2 m/s, comparing `HAL` with direct subscriptions that keep only the newest message:

| | Published at | Through `HAL` |
|---|---|---|
| Position | 83 Hz | changes 2 times per second; 0.30 s old on average, 0.55 s worst |
| Frontal / ventral image | 30 Hz each | 0.35 s old on average, 0.43 s worst |

At cruise speed that is about 1 m of position error. The newest camera frame is only 0.02 s behind the newest pose, so the delay is all in `HAL`, not in the simulator.

### Is it HAL or my loop rate?

My professor suggested it could be my own configuration: run the control once per tick and make ticks faster. So I tested exactly that: only `HAL` and `Frequency` in the process, one position read and one command per tick, counting how often the position changes while flying at 1 m/s:

| `Frequency.tick(...)` | Real loop rate | `HAL` position changes | Gap between pose messages `HAL` processed |
|---|---|---|---|
| 10 | 20 Hz | 2.0 /s | 0.50 s |
| 50 (default) | 98 Hz | 2.0 /s | 0.50 s |
| 200 | 373 Hz | 2.0 /s | 0.50 s |
| 1000 | 1686 Hz | 2.0 /s | 0.50 s |
| 50, with `HAL`'s internal spin interval set to 1 ms | 98 Hz | 49 /s (every tick) | 0.012 s |

The loop rate changes nothing; only `HAL`'s own spin rate does (last row).

**Why.** `HAL`'s drone node (aerostack2's `DroneInterface`) runs in its own thread that handles one callback and sleeps 0.05 s: the library's default 20 Hz, which the HAL template does not override. That is about 18 callbacks per second, shared in turn by nine subscriptions:

| Subscription | Callbacks handled per second | Published at |
|---|---|---|
| `controller/info` (four subscriptions) | 7.8 | about 40 Hz combined |
| `self_localization/twist` (two subscriptions) | 4.0 | about 167 Hz combined |
| `self_localization/pose` | 2.0 | 83 Hz |
| `platform/info` | 2.0 | 10 Hz |
| `/clock` | 2.0 | about 190 Hz |

Pose gets 2 of the 18.

### Fix and effect

Same decision as in P1: **`HAL` to command, my own subscriber to read**. `sensors.py` subscribes to `/drone/self_localization/pose`, `.../twist` and both camera topics with a queue of 1, and `image(name)` returns the frame together with its timestamp. Commands and the landed state still go through `HAL`.

Same 50 m trip, same controller:

| | `HAL` state | Direct state |
|---|---|---|
| Position updates | about 2 Hz | every loop tick |
| Overshoot at the survivors point | 0.6 m | 0.01 m |
| Overshoot back at the boat | about 0.6 m | 0.03 m |
| Trip time | 25 s | 24 s |

The alternative, setting `HAL`'s private spin interval, would fix the pose but not the cameras, which are throttled separately, and relies on a private attribute.

## 6. Search pattern

### Path planning or coverage?

Drone planners usually deal with Z as a real dimension: A*/Theta* on a voxel map (OctoMap), RRT*/PRM, then a smooth trajectory (minimum-snap, B-splines) and a reactive layer. That is for getting from A to B around obstacles. Over open sea there is nothing to avoid, so the problem here is **coverage**: fly over every part of an area so the camera sees all of it. Z is not planned; it is chosen once, because height decides how much water the camera sees and how big a face is in the image. So: **fixed height, 2D pattern.**

### Which pattern

The standard maritime SAR patterns:

| Pattern | Best when |
|---|---|
| Parallel track (lawnmower) | The target could be anywhere in a large area |
| **Expanding square** | There is a last known position with some uncertainty |
| Sector search | Small area, precise datum; it passes the centre many times |

We have exactly a datum, so **expanding square**: start at the given point and grow outwards, legs d, d, 2d, 2d, 3d, 3d… with d the lane spacing. For the same area it costs about the same distance as a lawnmower, but it searches the most likely place first and it only has straight legs and 90° turns, which is what the controller does best (turn in place, then fly). It is also the same family as the BSA spiral in P1.

### Height and lane spacing

Both cameras are the same model: 320 × 240 px, 59° horizontal field of view (focal length 283 px). At height h the ventral camera covers:

```
footprint width = 2 · h · tan(59°/2) = 1.13 · h
```

The height is the highest at which every face is still detected: **5 m** (section 7). That gives a 5.66 m footprint, and with **20 % overlap** between neighbouring lanes (faces are not points, and the drone wobbles) the lanes are **4.53 m** apart.

| Setting | Value | Why |
|---|---|---|
| `height` | 5.0 m | Highest at which every face is detected (section 7) |
| `overlap` | 0.2 | Shared between neighbouring lanes |
| `radius` | 20 m | Covers the farthest person (16 m from the point) with margin, when nothing was spotted |
| `margin` | 5 m | Beyond the farthest frontal candidate (section 9) |
| `min_radius` | 8 m | Never search less than this |
| `speed` | 4 m/s | Limited by the detector (section 11) |

With the 20 m radius the route is 20 waypoints and 448 m. With the spotter it shrinks (section 9).

**Is 5 m realistic?** It is low. Real SAR drones search at roughly 30–120 m (120 m is the EU open-category ceiling) and drop low only to confirm a contact or drop a float. They can because they carry 4K, zoom or thermal cameras: a person in cold water stands out thermally far more than their face does. Very low flight over water also has its own problems (downwash spray, waves). Here the camera sets the height: at 5 m a 0.4 m face is 23 px wide, right at Haar's 24 px window. With a real camera the same reasoning gives a much higher altitude.

## 7. Face detection

The people are flat pictures lying on the water, at any angle. The ventral camera looks straight down at them; the frontal one sees them edge-on and far away, so detection is the ventral camera's job alone.

### How many rotations

Haar (Viola-Jones) only finds faces close to upright, so every frame is also searched rotated. The question is how many rotations. I measured it on synthetic ventral images built from the six face textures, scaled to each height, rotated in 3° steps, with the camera's noise added. Each face is detected within a band of angles around upright; the rotation step has to be no wider than the **narrowest** band:

| Height | Face width in image | Narrowest band (worst face) | Rotations needed |
|---|---|---|---|
| 2–3 m | 38–57 px | 36° | 10 (every 36°) |
| 4 m | 28 px | 27° | 14 (every ~25°) |
| **5 m** | **23 px** | **21°** | **18 (every 20°)** |
| 6 m | 19 px | one face never caught even upright | — |
| 7 m and up | ≤ 16 px | almost no detections | — |

- **4 rotations** (90° apart) would need ±45° of tolerance; the real one is about a quarter of that.
- **8 rotations** (45° apart) missed every face at every height tested.

So **5 m with a rotation every 20°**. In the real sim (hovering over a face at several heights) detection works from 4 to 6 m, and at 7 m it starts landing on the chest instead of the face, so 5 m holds.

Each rotation is done on a canvas big enough for the rotated image (√(w² + h²)), so no corner is cut, and the hits are mapped back to the original image with the inverse transform. One face is usually found in two neighbouring rotations; hits closer than 15 px are one face.

| Setting | Value | Why |
|---|---|---|
| `rotation_step` | 20° | Below the narrowest band at 5 m (21°) |
| `scale_factor` | 1.1 | OpenCV default |
| `min_neighbors` | 3 | OpenCV default |
| `same_face_px` | 15 px | Hits from different rotations closer than this are one face |

### Cost

Haar is cheap by design: integral images and a cascade that rejects most windows after a few checks. Here it is about 7 ms per rotation, **0.12–0.15 s per frame** for all 18, so about 7 frames per second. That is too slow for the control loop, so detection runs in its **own thread** on the newest ventral frame and the loop only reads the results. Not every frame needs to be analysed: a face stays in view for many frames (section 11).

What is used in practice today is a CNN detector (YOLO family) trained with rotated examples, which finds faces or bodies at any angle in one pass. Needing 18 passes is the price of a detector trained only on upright faces.

### From a pixel to a position on the water

- **Image orientation** (checked at yaw 0 and 90 in the sim): image up = drone forward, image right = drone right.
- **Ray**: a pixel (u, v) is the direction `(up, right, −1)` in the body frame, with up and right its offset from the image centre divided by the focal length (283 px).
- **Attitude**: the camera is fixed to the body, and the drone tilts when it speeds up or brakes. At 5 m a 5° tilt moves the estimate about 0.45 m, so the ray is rotated with the **full attitude** (the quaternion), not only the yaw.
- **Water**: the rotated ray from the drone's position is cut with the sea, z = 0.
- **Which pose**: frames are about 0.02 s behind the pose (4 cm at 2 m/s), so the newest pose is used with the newest frame.

### Haar fires on our own boat

The first full test reported faces on the boat's landing pad and frame (5 false detections). Detections are now only recorded **inside the search area**, which is also what a real mission would do: the boat is not someone to rescue.

## 8. From faces to people

The same person is seen in many frames, each time at a slightly different estimated position. Instead of removing duplicates, detections are **averaged**:

- A new detection within **2 m** of a known person updates that person (running average of the position, hit count + 1).
- Otherwise it starts a new one.
- A person is only **confirmed after 3 hits**, so a single stray detection on a wave never becomes a person.

The 2 m radius is well above the position error (about 0.3 m) and well below the spacing between people (the closest two are 4.2 m apart).

Positions are kept in local metres and only converted for the report, which gives each person in local, UTM and GPS coordinates:

```
found 6 people (6 candidates spotted ahead on the way):
  1: x= 35.91 y=-35.24 m | UTM 30T 430528.1 E 4459126.8 N | 40.279741, -3.817213 | 79 hits
  2: x= 41.67 y=-39.19 m | UTM 30T 430533.8 E 4459122.9 N | 40.279706, -3.817145 | 79 hits
  3: x= 39.98 y=-33.24 m | UTM 30T 430532.1 E 4459128.8 N | 40.279759, -3.817165 | 151 hits
  4: x= 37.75 y=-30.54 m | UTM 30T 430529.9 E 4459131.5 N | 40.279784, -3.817192 | 56 hits
  5: x= 31.56 y=-39.68 m | UTM 30T 430523.7 E 4459122.4 N | 40.279701, -3.817263 | 140 hits
  6: x= 24.11 y=-34.72 m | UTM 30T 430516.3 E 4459127.3 N | 40.279745, -3.817352 | 33 hits
```

## 9. Frontal spotter

The ventral camera only sees 5.7 m of water at a time. On the way to the area, the frontal camera sees the whole sea ahead, and although it cannot recognise a face from there, it can see that **something is not water**.

### Detection

There is no ready-made OpenCV function for this, but plain OpenCV is enough:

1. Compare each pixel with a heavy **median blur** of the image (21 px), which is the sea around it without small things on it.
2. What differs by more than 18 grey levels is a candidate pixel.
3. The sky (flat light grey, brighter than any water) is masked out.
4. Connected pixels are one candidate.

### Counting them did not work

The first version counted candidates per frame. It said 8, then 7: up close a body breaks into several blobs, and two people overlap for most of the approach. Limiting it to more than 25 m away and taking the most common count still flipped between 5, 6 and 7. As a count it cannot be trusted: stopping the search when "found = spotted" could leave someone in the water.

### Where they are did

Each blob is placed on the water with the **same ray-to-sea step as the ventral detector**, through the frontal camera. Blobs from many frames are averaged into candidates (within 3 m: at 40 m one pixel row is about 1 m of depth), and a candidate has to appear in at least 20 % of the frames looked at.

On a transit test (869 frames) the six bodies came out **0.1–0.9 m** from where they are, plus one ghost between two close people, which does no harm.

### What it is used for

The planner centres the square on the candidates and grows it only as far as the farthest one plus 5 m. With fewer than 2 candidates it keeps the GPS point and the full 20 m.

| | GPS point only | With spotter |
|---|---|---|
| Square centre | 7 m from the people | 1.2 m from the people |
| Radius | 20 m | 14.7 m |
| Waypoints | 20 | 16 |
| Route | 448 m | about 20 % shorter |

A moderate gain: a shorter sweep that starts where the people are. It is still a full sweep, so anyone the spotter missed is still covered.

## 10. Battery and return to the boat

### Clock and numbers

The battery runs in **sim time** (pose timestamps), so a slow simulator does not change the result.

| Setting | Value | Why |
|---|---|---|
| `endurance` | 180 s | Flight from full to empty, scaled with the area |
| `reserve` | 15 % | Never land with less, for wind or a missed landing |
| `charge_time` | 10 s | Empty to full: on a real boat, a battery swap |
| `home_speed` | 3.0 m/s | Average on the way back, braking included (cruise is 6 m/s) |
| `landing` | 10 s | What landing takes |

### When to go back

Not a fixed percentage. The threshold is what the trip home costs from where the drone is, plus the reserve:

```
threshold = (distance home / home_speed + landing) / endurance + reserve
```

This is the idea behind commercial drones' "smart return to home": a fixed 30 % would be too much next to the boat and maybe too little at the far end of the search.

When it triggers, the drone saves **its exact position**, goes home, lands, charges until full, takes off, flies back to that point and continues the leg it was on.

```
battery 28%: back to the boat, search left at (21.3, -26.9), waypoint 12/16
charged, back to (21.3, -26.9)
```

`takeoff` and `land` block, so one loop step can cover all of a landing. That time was first counted as charging; now any step that started or ended in the air counts as flight.

## 11. Speed

The first version flew at 2 m/s searching and 3 m/s in transit. Transit can go much faster, because nothing has to be seen on the way: **6 m/s**. Searching is limited by detection:

```
tries per face = (footprint length / speed) × detector frames per second
               = (4.25 m / 4 m/s) × 7 fps ≈ 7
```

At **4 m/s** each face still gets about 7 tries (3 hits confirm a person); above about 6 m/s it drops below 5. Measured at 4 m/s, every person got 33–151 hits.

Real SAR drones cruise at 10–15 m/s and are limited by the same thing plus motion blur. The sim renders no blur, so a real camera would need either a lower speed or a shorter exposure.

| | 2 / 3 m/s | 4 / 6 m/s |
|---|---|---|
| Mission time (sim) | over 10 min, 3 recharges | 4–5 min, 1 recharge |
| People found | 6 / 6 | 6 / 6 |

## 12. Visualization

![Exercise interface](images/p2/interface.png)

*The exercise during a run. Left image: frontal camera with the HUD. Right image: live top-down map with the ventral camera in the corner.*

### HUD on the frontal camera

![HUD](images/p2/hud.png)

Like a real drone app: state, battery bar (green, orange near the return threshold, red below it), speed, height, compass heading, people found and candidates spotted. During transit the spotter's blobs are circled.

### Live map

`trace.py` draws the top-down map shown in the GIF: the boat and the GPS point, the planned route (the part already flown darker), the flown path, the ventral footprint, every raw detection, the people, the frontal candidates, and time, state and battery.

Unibotics has two image panels, so the map goes on the right one with the ventral camera pasted in its corner. To keep it cheap enough to draw live:

- What only grows (flown path, detections) is drawn **once** on its own layer, so a redraw costs the same at the end of the mission as at the start.
- The map is redrawn 5 times per second of sim time; the rest of the ticks only add the new path segment.
- One frame per second is also saved, and `python3 trace.py <folder> mission.gif` turns them into the GIF.

Measured offline over 1200 ticks: 0.4 ms per tick on average, 14 ms worst (the ticks that redraw and save).

## 13. Problems found

| Symptom | Cause | Fix |
|---|---|---|
| Drone overshoots every waypoint by 0.6 m and weaves | `HAL` state 0.3–0.55 s old | Own subscribers with queue 1 (section 5) |
| Drone takes off and then ignores every command | `set_cmd_mix` rejects integer heights | Cast every value to `float` |
| 5 "faces" on the boat | Haar fires on the landing pad and frame | Record detections only inside the search area |
| 4 or 8 rotations miss faces | Haar tolerates only ±10° of tilt at 5 m | 18 rotations (section 7) |
| Spotter count flips between 5 and 8 | Bodies split into blobs, people overlap | Use where candidates are, not how many |
| Battery charges while landing | `land()` blocks, so its time fell into the next step | Steps that start or end in the air count as flight |
| Drone flew about 500 m out to sea | Stopping `code.py` mid-flight leaves the last velocity command running | Stop the exercise only when landed. A real drone would have a failsafe |
| Survivors 60 m from where they should be | Axes on the exercise page are wrong | East/north, like UTM (section 3) |

## 14. Results

Full run in Unibotics (the GIF at the top):

| | |
|---|---|
| People found | **6 / 6**, all of them by 93 s |
| Frontal candidates | 5 (6 plus one ghost in my test runs: the count varies, the positions are what is used) |
| Search | 16 waypoints, lanes 4.5 m apart |
| Recharges | 1: turned back at 27 % at 131 s, landed with 16 %, back in the air about 15 s later |
| Mission time | 254 s of sim time, landed with 49 % |

![Final map](images/p2/final_map.png)

*End of the run. Grey: the trip out, the return to charge, the way back to where the search was left, and the final return.*

Position error of each person against the actual face (measured in my test runs; the face is about 1 m from the model's origin in the world file, so the comparison is against the face, not the `<pose>`):

| | 2 m/s, GPS point only | 4 m/s, with spotter |
|---|---|---|
| Error per person | 0.12–0.32 m | 0.13–0.27 m |
| Hits per person | 20–61 | 33–151 |
| False people | 0 | 0 |

Full video: [youtu.be/wS3ZzdskazU](https://youtu.be/wS3ZzdskazU)

## 15. Limitations and future work

- **Haar is the bottleneck.** It needs 18 passes per frame and a 5 m search height. A detector trained on rotated faces or on whole bodies (YOLO) would allow one pass, more height and a wider sweep.
- **5 m over the sea is not realistic** for a real drone (downwash, waves); the camera's resolution is what forces it.
- **The spotter is a hint**, tuned on this world: a flat grey sky and calm water. Real glare, waves or a bright sky would need a different background model.
- **The battery is linear in time.** A real one drains faster at high speed, in wind and in cold, and its percentage is not linear either.
- **No failsafe**: if the program stops mid-flight the drone keeps its last command. A real platform would hover or return on lost link.
- **The search stops when the square is done**, not when everyone is found. With a count it could trust (the spotter's is not), it could stop earlier.
