# Autonomous Infrastructure Inspection

ROS 2 workspace for Boston Dynamics Spot: the robot maps a site with its
built-in depth cameras, works out the best places to scan from the map it
built, parks at each and asks the operator for a laser scan, then walks back
to where it started.

![Spot exploring a warehouse bay, mapping as it walks](docs/spot-demo.gif)

```bash
cp config/credentials.env.example config/credentials.env   # Spot login, once per robot
./scripts/run_field.sh mission                 # the field pipeline
./scripts/run_field.sh test                    # same, but the robot never moves
./scripts/run_field.sh bench                   # reduced bringup, no mapping
```

Settings live in `config/site.env`, which is in git: change one, push, and the
robot picks it up on its next pull. Only the login is local, in
`config/credentials.env`, and per-robot overrides go in `config/local.env`;
both are ignored by git, so a pull never has to merge them.

Motion stays off until `ROBOT_GOAL_BRIDGE=true` and
`ROBOT_GOAL_BACKEND=spot_sdk` are set. Before that the
stack proposes goals without moving anything. Setup for both machines is in
**[docs/INSTALL.md](docs/INSTALL.md)**.

## How it works

```text
Spot depth cameras ─► occupancy map ─┬─► PHASE 1  frontier goals
                                     └─► PHASE 2  scan vantages
                                                   │
                                          Spot SE2 walk command
                                          (Spot's own obstacle
                                           avoidance runs under it)
                                                   │
                                          arrival verified over TF
                                                   │
                                          phase 2: trigger the X7,
                                          stand still until it's done
                                                   │
                                          walk home, wait for the E57
```

**The depth cameras build the map — nothing else.** All five of Spot's stereo
pairs are pulled in one RPC per tick and fused into one accumulated occupancy
grid. A cell is unknown only when no camera has ever seen it, so the frontier
planner explores real terrain instead of blind spots.

**Explore first, then scan — no object detection.** Where the robot goes
depends only on the shape of the map. Phase 1 sweeps a bounded radius, always
taking the frontier with the best payoff-per-metre. Phase 2 runs once the map
is as good as it will get, scoring free cells by *openness* × *centrality*.

**The scanner never closes the loop.** The X7 writes to its own SD card and
nothing it produces feeds localization, mapping, or planning. The operator
uploads the E57 at the end, once the robot is home.

## The sensor, and what it costs

Spot's five stereo pairs are projector-assisted, 424×240, and useful from
about **0.3 m to 4 m** — a 360° ring, but a short one. They drop out on flat,
low-texture surfaces. Everything below follows from that.

| Setting | Sized for | Default |
|---|---|---|
| `MAP_DEPTH_MAX_RANGE_M` | writing free space | 3.5 |
| `EXPLORATION_RADIUS_M` | a sweep that finishes | 15.0 |
| `EXPLORATION_MAX_GOAL_TRAVEL_M` | frontier goal cap, *on foot* | 8.0 |
| `PLANNER_TRAVEL_DECAY_M` | staying greedy and nearby | 4.0 |
| `SCAN_MAX_LEG_TRAVEL_M` | walk between scan stations | 8.0 |
| `SCAN_LANDMARK_RANGE_M` | structure registration can key on | 3.5 |
| `SCAN_OPENNESS_RADIUS_M` | mapped free space around a vantage | 1.5 |

Two behaviours are not retuning but real design, and both exist because an
open site is the hard case:

- **Rays that saw nothing are published too**, tagged `ray=1`, and the map
  integrator clears along them. Over open ground almost every pixel returns
  nothing, so without this no cell is ever marked free — and no free cells
  means no frontiers and nowhere to scan from. Each ray is cut where it leaves
  the mapped height band, so an upward one cannot erase what it flew over.
- **The obstacle band is measured from the ground**, not the body
  (`SPOT_DEPTH_MIN_HEIGHT_M` 6 cm), so a kerb or a pallet is an obstacle. Its
  floor rises with range (`SPOT_DEPTH_GROUND_SLOPE_TOLERANCE`, 6 cm/m) so a
  downslope is not read as a ring of walls. The trade: at 3 m a 15 cm kerb and
  a 3° downslope are the same height, so **low objects resolve as the robot
  closes on them.**

Frontiers are scored by the walk through observed free space, not a straight
line (`EXPLORATION_USE_TRAVEL_DISTANCE`). At 4 m the map is a narrow tube along
wherever the robot has walked, and a straight line to a distant frontier
crosses ground nothing has seen.

## Localization

Spot's **`vision` frame** — its own *visual* odometry, drift-corrected and
gravity-aligned (`SPOT_LOCALIZATION=true`, `ROBOT_WORLD_FRAME=vision`).
`spot_localization_bridge` publishes it as the `vision -> body` TF, and the
map, both planners and the walk home all live in that frame.

Spot's leg/joint-encoder **`odom` frame is deliberately never used** — not for
the map, not for the pose, not for the walk home. An optional
`robot_localization` EKF (`FUSED_LOCALIZATION=true`) blends the vision pose
with a navX IMU's heading; it is off by default.

Depth images need only a login — **no lease, no E-Stop, no motor power.**

## Mission lifecycle

| State | What happens |
|---|---|
| `EXPLORING` | The frontier planner picks goals; every arrival is a breadcrumb. |
| `SCANNING` | Exploration is gated off; the scan planner drives to each vantage and waits for the operator to release it. |
| `RETURNING` | Breadcrumbs replayed in reverse, ending at the start pose. |
| `AWAITING_UPLOAD` | Home. The mission stays open until the E57 is filed. |
| `COMPLETE` | Summary written to `MISSION_SUMMARY_PATH`. |

Exploration ends on whichever comes first: no frontier left inside
`EXPLORATION_RADIUS_M`, the station limit, the excursion limit
(`MISSION_MAX_EXCURSION_M`, 20 m), a duration cap, or `/mission/return_home`.
The scan phase is operator-paced and waits indefinitely by default.

## Scan planning

Stations are chosen as a **chain**, not as the top few cells on the map,
because the clouds have to register to each other afterwards.
Each must clear two gates against the previous station (and the first against
the start pose, where the reference scan is taken):

- **A short walk** — `SCAN_MAX_LEG_TRAVEL_M`, measured through free space on
  the map, so a vantage behind a wall counts as the detour it is.
- **Shared landmarks** — the planner raycasts the map from each candidate to
  work out what the scanner would see, and requires at least
  `SCAN_MIN_SHARED_VIEW_FRACTION` (30%) in common with the previous station,
  over structure with enough extent, width and spread of bearing to constrain
  the fit. The spread figure is what rejects a single flat wall: plenty of
  shared points, but the merge can slide along it.

If nothing at `SCAN_MIN_SEPARATION_M` shares enough, the spacing relaxes
towards `SCAN_MIN_SEPARATION_FLOOR_M` before the chain is abandoned. When it
still fails, the chain just ends and `/infrastructure/planner_status` says what
the best rejected vantage managed, so the thresholds can be calibrated against
the real site.

These are geometric heuristics on a 2D map, not a promise that the
registration will succeed. `SCAN_MIN_SHARED_VIEW_FRACTION` is the first knob to
touch. **On an open site the chain will often stop after one station** — the
gate keys on structure the map saw within 3.5 m while the X7 sees far past
that, and loosening it buys scans that will not merge.

At each vantage the robot holds position and **waits for a human** to press
*"Next scan location"* in the Windows console. It does not advance on a file
export or a timer unless you set `SCAN_WAIT_TIMEOUT_SEC` above zero.

## Topics

| Topic | What |
|---|---|
| `/depth/points` | the fused cloud from Spot's five cameras — the only sensor input |
| `/mapping/occupancy` | the accumulated occupancy grid both planners read |
| `/infrastructure/inspection_goal` | where the robot is being sent, whoever sent it |
| `/infrastructure/planner_status` | why — including which gate stopped a scan chain |
| `/mission/state` | `EXPLORING` → `SCANNING` → `RETURNING` → `AWAITING_UPLOAD` → `COMPLETE` |
| `/mission/scan_required`, `/mission/scan_complete` | the X7 handshake with the Windows console |
| `/mission/waypoint_arrived` | arrival, verified against TF |
| `/spot/odom`, `/navx/imu` | the hardware bridges |

Three nodes publish `/infrastructure/inspection_goal`;
`/mission/allow_exploration` and `/mission/start_scanning` guarantee only one
of them is driving at a time.

## Test runs

`./scripts/run_field.sh test` is the mission with the legs left out. It is the
same bringup as `mission` — Spot is connected for real, its five depth cameras
build a real map, the planners pick real frontiers and real scan vantages —
and only the last step is withheld. Instead of walking, each motion command is
written to a journal:

```jsonc
{"event": "withheld_command", "seq": 3,
 "goal_frame": "vision", "goal": {"x": 6.4, "y": -2.1, "yaw": 0.9},
 "command_frame": "vision",
 "would_command": {"goal_x": 6.4, "goal_y": -2.1, "goal_heading": 0.9},
 "spot_body_now": {"x": 1.0, "y": -0.5, "yaw": 0.2},
 "would_travel": {"distance_m": 5.6, "turn_rad": 0.7, "estimated_sec": 12.6},
 "withheld": ["lease", "power_on", "stand", "robot_command"]}
```

`would_command` is the exact SE2 trajectory Spot would have been sent, after
the same frame maths a real run does, checked against Spot's own live snapshot
of where its body is. So a test run exercises the whole chain a field run
depends on — credentials, clock sync, all five cameras, the map, the planners,
the frame conversion, the console round trip — and stops one call short.

**What makes it safe is that no lease is ever taken.** Without a lease Spot's
firmware rejects motion commands outright, so this is a structural guarantee
rather than a promise not to call the wrong function. Standing and powering on
are motion too, and are skipped for the same reason.

The robot does not move, so nothing can confirm arrival by TF. Each leg
instead ends on the clock, paced by `RECORD_WALK_SPEED_MPS` and
`RECORD_TURN_SPEED_RADPS`, which keeps the scan gate and the mission timeouts
under roughly the pressure they meet in the field. Two consequences worth
knowing: the map only ever grows from where you parked, and the mission-end
conditions that depend on travel (`MISSION_MAX_EXCURSION_M`) never trip — set
`MISSION_MAX_STATIONS` to end a test run.

```bash
./scripts/run_field.sh test
ros2 topic echo /infrastructure/navigation_status   # WOULD WALK ... live
jq . /tmp/mission_motion_journal.jsonl              # afterwards
```

## Replaying a run

Every mission and test run records what the cameras saw to
`~/inspection_sessions/<timestamp>/`, sparsely — a voxel-filtered cloud per
frame plus the robot's pose. It is the only record of the depth data: the
occupancy map is a 2D flattening of it, and the mission summary is a few poses.

```bash
python3 tools/replay/replay.py ~/inspection_sessions/session_20260903_141500 --info
```

Three ways to look at one, for three different jobs:

```bash
--ply site.ply     # one merged cloud for CloudCompare, MeshLab, Blender
--still shot.png   # a top-down figure: what was seen, where the robot walked
--frames out/      # a PNG per frame, so the map filling in becomes a video
```

`--color camera` instead of the default height colouring is the extrinsics
check as a picture: five contiguous wedges forming a ring means the extrinsics
are right.

The tools need only numpy (and matplotlib for the images) — no ROS, no Spot
SDK — so a session copies off the Jetson and opens on any laptop.

## Checking it works

- **Extrinsics.** Every point is tagged with the camera that saw it. Colour
  `/depth/points` by `intensity` in RViz and look straight down: five
  contiguous wedges forming a ring is correct. A vertically mirrored map means
  a sign error on the optical `+y` — easy to miss, since the ground still
  looks like a plane.
- **Scale.** Flat-floor points should sit within a couple of centimetres of
  the ground plane across the whole band. Spot's depth scale is **999**
  counts/m, not 1000.
- **Density.** `SPOT_DEPTH_DECIMATE=1` gives the full ~100–500k-point capture
  for a tape-measure check; the default 2 is what the map wants.

## Windows console

Scanning software runs on Windows. There are two Windows jobs — the
**scanner console** (your scanner's own software, on the X7's Wi-Fi) and the
**robot console** (this project's app, on Spot's Wi-Fi) — and one radio
cannot be on both networks.
So either one machine with a USB Wi-Fi dongle, or two Windows tablets with one
job each. **Spot is the link to the robot** either way: the Jetson is wired to
its payload port and there is no field router. See
[docs/INSTALL.md](docs/INSTALL.md) Part 3 for both options.

Install Python 3.12, then:

```text
tools\robot_console\Install Windows Dependencies.bat
py tools\robot_console\console_app.py
```

`Start Mission` SSHes into the Jetson and launches the stack. `Next scan
location` releases the robot from SCAN. `Finish Mission` closes the run once
the robot is home — the mission manager waits for it, and nothing ends
without it.

## Build and test

```bash
python3 -m pip install --user --break-system-packages -r requirements-field.txt
cd ~/ros2_ws && source /opt/ros/jazzy/setup.bash
colcon build --symlink-install && source install/setup.bash
colcon test --packages-select defect_detection && colcon test-result --verbose
```

## License

Copyright (c) 2026 Texas Department of Transportation (TxDOT). Licensed under
the Apache License, Version 2.0 — see [LICENSE](LICENSE).
