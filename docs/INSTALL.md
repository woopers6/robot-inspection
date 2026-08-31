# Installation Guide (from scratch)

This guide takes you from **nothing installed** to a **working inspection
mission**, in plain steps. You do not need to be a ROS expert — just follow it
top to bottom. Where a step is easy to get wrong, there's a **✅ Success check**
so you know it worked before moving on.

---

## What you're building

A robot (Boston Dynamics **Spot**) walks around a site, builds a map with its
own built‑in depth cameras, drives itself to the best spots, and takes 3D laser
scans with a **Trimble X7** scanner. You supervise it from Windows.

There are always **two jobs** on the Windows side, and they sit on different
Wi‑Fi networks:

| | **Jetson** (rides on Spot) | **Scanner console** | **Robot console** |
|---|---|---|---|
| Runs | mapping, planning, driving Spot | Trimble **Perspective** | the **bridge app** |
| Talks to | Spot, over the payload port | the **X7**, over its own Wi‑Fi | the **Jetson**, over Spot's Wi‑Fi |

**You can do those two jobs on one machine or on two** — that is
[Option A vs Option B](#part-3--connect-the-network) in Part 3, and it is the
one real choice in this guide. Nothing else changes between them.

Neither console does any mapping or driving. If one drops offline mid‑mission
the robot keeps mapping and walking — it just can't take a scan until it's
back.

---

## Before you begin

**Hardware you need:**
- Spot robot, powered, with its tablet controller.
- An **NVIDIA Jetson Orin** (Nano/NX/AGX) mounted on Spot as a payload.
- A **Trimble X7** scanner (with its tripod).
- Windows, for the scanner console and the robot console. **Either:**
  - **Option A** — one Windows laptop or tablet, plus a **USB Wi‑Fi adapter**,
    so it can be on the scanner's Wi‑Fi *and* Spot's Wi‑Fi at once; or
  - **Option B** — **two Windows tablets**, one on each Wi‑Fi, no adapter.

  A single radio cannot be on two Wi‑Fi networks at once, so it is one machine
  with two radios or two machines with one each. Part 3 covers both. No field
  router is needed either way — **Spot's own access point is the network.**
- Trimble **Perspective**, installed on whichever machine holds the scanner
  console.

**Accounts / software you need:**
- The **GitHub repository** (this project). If it's private, make sure your
  GitHub account has access before you start.
- Spot login: its **IP address, username, and password**.
- Trimble Perspective already installed and **paired with your X7** — confirm
  you can take a scan from Perspective alone *before* adding any of our software.

**Roughly how it goes (about half a day the first time):**
1. **Jetson** — download the code and install the robot software (most of the work).
2. **Robot console** — download the code and install the bridge app.
3. **Network** — the Jetson is wired to Spot; the robot console joins Spot's
   Wi‑Fi. This is where you choose Option A or Option B.
4. **First run** — test with no hardware, then a supervised real mission.

> **Tip:** do Part 3 (network) early. It is the part most likely to surprise
> you, and it needs nothing but the robot powered on.

---

## What gets installed where (read this first)

This is the most common source of confusion, so keep it straight:

> **The entire robot pipeline — ROS, mapping, planning, Spot, the cameras —
> runs on the JETSON. Windows runs ONLY the consoles (Trimble Perspective and
> the bridge app). No part of the ROS pipeline runs on Windows.**

| Software | **Jetson** (Ubuntu, on Spot) | **Windows** |
|---|:---:|:---:|
| ROS 2 Jazzy (+ `ros-jazzy-*` packages) | ✅ | ❌ |
| Python mapping libs (`numpy`, `opencv-python`, `pyyaml`) | ✅ | ❌ |
| Spot SDK (`bosdyn-client`) | ✅ | ❌ |
| `colcon build` of this project | ✅ | ❌ |
| **Trimble Perspective** (vendor app) | ❌ | ✅ |
| **Python 3.12 for Windows** + bridge‑app deps | ❌ | ✅ |
| This project's code (git clone) | ✅ full workspace | ✅ only the `tools/trimble_perspective_bridge` folder is used |

In one line: **anything about ROS / Spot / the cameras → Jetson only. Anything
about Trimble Perspective → Windows only.** The two machines just message each
other over the network (Part 3).

---

## Part 1 — Set up the Jetson (the robot's computer)

Do all of this **on the Jetson** (SSH in, or plug in a monitor + keyboard).

### 1.0 Check what you have, and install the basics

Every later step depends on your Jetson's software version, so check first, and
install the tools you'll need to download the code:

```bash
cat /etc/nv_tegra_release            # shows your JetPack/L4T version
sudo apt update
sudo apt install -y python3-pip git curl
```

This guide assumes **JetPack 6** (based on Ubuntu 24.04). If yours is older
(Ubuntu 22.04), see the note in step 1.2.

### 1.1 Download this project (the code)

**What this is:** the robot software lives in a GitHub repository. You "clone"
(download) it into a folder called `ros2_ws` in your home directory — that
folder is your **workspace**, and the rest of this guide runs commands from
inside it.

```bash
cd ~
git clone https://github.com/arunvaradarajan8/TxDOTAutonomousInfrastructureInspection.git ros2_ws
cd ros2_ws
```

**✅ Success check:**
```bash
ls          # you should see: src  scripts  config  docs  tools  README.md ...
```

> If `git clone` asks for a username/password, the repo is private — log in with
> your GitHub account (or a personal access token). If you were given a `.zip`
> instead, unzip it to `~/ros2_ws` and continue.

### 1.2 Install ROS 2 Jazzy (the robot framework)

**What this is:** ROS 2 is the plumbing all the robot programs use to talk to
each other. "Jazzy" is the specific version. Copy‑paste this whole block:

```bash
sudo apt install -y software-properties-common
sudo add-apt-repository universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

sudo apt update
sudo apt install -y ros-jazzy-ros-base ros-dev-tools
sudo apt install -y \
  ros-jazzy-cv-bridge \
  ros-jazzy-vision-msgs \
  ros-jazzy-nav2-msgs \
  ros-jazzy-tf2-ros \
  ros-jazzy-tf2-geometry-msgs \
  ros-jazzy-message-filters \
  ros-jazzy-rviz2

# Make ROS available in every new terminal automatically:
echo 'source /opt/ros/jazzy/setup.bash' >> ~/.bashrc
source /opt/ros/jazzy/setup.bash
```

**✅ Success check:**
```bash
ros2 --help        # should print ROS command help, not "command not found"
```

> **On Ubuntu 22.04?** Jazzy has no packages for it. Either update to a JetPack
> release built on 24.04, or run everything inside the official `ros:jazzy`
> Docker container (`docker run --runtime nvidia ...`). **Don't** try to compile
> ROS from source on the Jetson — it takes hours and breaks on updates.

### 1.3 Install the Python libraries

**What this is:** the mapping and planning are plain math (NumPy) — there's no
AI model to install, no GPU setup. Just a few Python packages:

```bash
pip3 install numpy pyyaml
```

### 1.4 Install the Spot SDK

**What this is:** the code that lets the Jetson talk to Spot — its depth
cameras, its pose, and its motion. Listed in `requirements-field.txt`:

```bash
cd ~/ros2_ws
pip3 install --user -r requirements-field.txt
```

### 1.5 The depth cameras (nothing to install)

**What this is:** Spot's own five stereo pairs — front‑left, front‑right, left,
right, and back — are the mapping sensor. There is no camera driver to install
and no USB camera to plug in. Our `spot_depth_cloud` node pulls the depth
images straight off the robot over the Spot SDK you installed in step 1.4 and
publishes one fused point cloud on `/depth/points`.

Pulling images needs **only a login** — no lease, no E‑Stop, no motor power. So
you can test this with Spot sitting still and unpowered:

```bash
ros2 topic hz /depth/points     # while ./scripts/run_field.sh mission is up
```

> **What these cameras are.** Projector‑assisted stereo, 424×240, a full 360°
> ring around the robot but useful only from about **0.3 m to 4 m**. They are
> not lidar and not a long‑range payload camera. Every distance in the mission
> settings is sized for that reach, so a big site will map slowly, and flat
> untextured walls will drop out. Expect a good map of a small cluttered area.

> **Localization is the camera, not the legs.** The mission gets the robot's
> position from Spot's **`vision` frame**, which is Spot's own *visual*
> odometry — drift‑corrected and gravity‑aligned. Spot's leg/joint‑encoder
> (`odom`) frame is **not** used at all. Nothing extra to run: the
> `spot_localization_bridge` publishes it, and `SPOT_LOCALIZATION=true` in
> `field.env` turns it on.

> **Checking the cameras line up.** In RViz, colour `/depth/points` by
> `intensity` and look straight down at the robot. Every point is tagged with
> the camera that saw it, so five contiguous wedges forming a ring means the
> geometry is right. A map that looks mirrored top‑to‑bottom means something
> is wrong with the camera geometry, not with your driving.

> **On a big open site**, most of what the cameras report is "nothing within
> 4 m", and the few things worth mapping are lying on the ground. The stack is
> set up for that: rays that saw nothing are what fill the map in with free
> space, and the obstacle band starts 6 cm off the ground so a kerb or a
> pallet counts. Two things to expect in the field:
>
> - **low objects appear late.** Past about 2 m a low object and a slight
>   downslope look identical, so the robot picks them up as it gets closer.
> - **the scan chain may stop after one station.** Registration keys on
>   structure the map saw, and on an open site there is little of it within
>   4 m. The planner prints why on `/infrastructure/planner_status`.

### 1.6 (Optional) Fused localization

**Skip this** — leave it off. Localization comes from Spot's vision frame
alone (step 1.5). This optional EKF blends that pose with a navX IMU's heading
to hold direction over a long excursion. Both inputs are still camera/IMU;
Spot's joint‑encoder odometry stays out either way. Turn it on only if you
have a navX fitted and want it:

```bash
sudo apt install -y ros-jazzy-robot-localization   # only if FUSED_LOCALIZATION=true
```

Details (the `ekf.yaml` inputs, the navX IMU bridge) are in
`launch/fused_localization.launch.xml`. Keep `FUSED_LOCALIZATION=false`.

### 1.7 Build the software

**What this is:** "building" compiles our code into something ROS can run. Run
this from the workspace folder:

```bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash        # load what you just built into this terminal
```

**✅ Success check:** the build ends with `Summary: N packages finished` and no
red `Failed` lines.

> Every new terminal needs `source install/setup.bash` before running the
> robot. To automate it: `echo 'source ~/ros2_ws/install/setup.bash' >> ~/.bashrc`

### 1.8 Configure your site settings

**What this is:** one file holds all your site‑specific values (Spot's password,
the robot console's address, etc.). Copy the template and edit it:

```bash
cd ~/ros2_ws
cp config/field.env.example config/field.env
nano config/field.env            # or any editor
```

At minimum, set:
- `SPOT_IP`, `SPOT_USERNAME`, `SPOT_PASSWORD` — how to reach and log into Spot.
- `TRIMBLE_WINDOWS_URL` — the robot console on Spot's Wi‑Fi, e.g.
  `http://192.168.80.20:8765`
  (you'll finalize this in Part 3).

Everything else has a working default. There is no camera driver to point at:
Spot's depth cameras are published by our own node on `/depth/points`, and
`MAP_DEPTH_POINTS_TOPIC` already matches. You can confirm it once the stack is
running:

```bash
ros2 topic hz /depth/points
```

### 1.9 Check the install

There is no simulator — the depth cameras are Spot's own, so the robot is the
test rig. Power Spot on and put it on the payload network, then work outward
from the cheapest check:

```bash
./scripts/field_preflight.sh mission   # SDK installed? Spot answering?
./scripts/run_field.sh test            # the whole pipeline, robot stays put
```

`test` mode is the rehearsal that the missing simulator would have given you.
It connects to Spot for real and runs the entire mission, but writes every
motion command to a journal instead of sending it — no lease is taken, so
Spot cannot move. See [§4.0](#40-rehearse-indoors--test-mode).

---

## Part 2 — Set up the robot console (the bridge app)

This machine runs Trimble Perspective (which you already have) plus our small
**bridge app** — and **nothing from Part 1**: no ROS, no Spot SDK, no camera
driver, no `colcon build`. Just Perspective, Python 3.12, and the bridge.

### 2.0 Get the code onto the robot console

The bridge app is part of the same project, so you need the code here too. Two
easy ways:

- **Easiest:** on the GitHub page, click the green **Code ▸ Download ZIP**, then
  unzip it (e.g. to `C:\inspection`).
- **Or with Git:** install [Git for Windows](https://git-scm.com/download/win),
  then in a folder run
  `git clone https://github.com/arunvaradarajan8/TxDOTAutonomousInfrastructureInspection.git`.

### 2.1 Prerequisites

1. **Trimble Perspective** installed and already taking scans from your X7. Get
   this working on its own first — debugging the scanner and our software at the
   same time is painful.
2. **Python 3.12 for Windows** from [python.org](https://www.python.org/). During
   install, **tick "Add python.exe to PATH."**

### 2.2 Install and start the bridge app

In a Command Prompt, go into the folder you just downloaded, then:

```text
cd tools\trimble_perspective_bridge
"Install Windows Dependencies.bat"
py windows_app.py
```
(or just double‑click **`Launch Trimble Bridge.bat`**.)

**✅ Success check:** a window titled "TxDOT Inspection Console"
opens, and a browser dashboard appears at `http://127.0.0.1:8765`.

### 2.3 Point it at the Jetson

In the app's **Settings** tab:

| Setting | Value |
|---|---|
| `jetson_host` | the Jetson's payload‑network IP, e.g. `192.168.50.5` |
| `jetson_user` | your Jetson login name |
| `jetson_workspace` | `~/ros2_ws` |
| `jetson_mode` | `mission` |
| `windows_advertise_host` | this machine's address on Spot's Wi‑Fi, e.g. `192.168.80.20` |
| `mission_output_dir` | where the final E57 file is saved |
| `auto_transfer` | **off** — scans stay on the scanner's SD card |
| `export_dir` | **Option A only** — Perspective's scan export folder. Leave it alone in Option B; this machine cannot see the scanner tablet's disk. |
| `perspective_exe` | **Option A only** — lets the app launch Perspective. Blank in Option B. |

### 2.4 Open the Windows firewall

Windows silently blocks the Jetson otherwise. In an **Administrator** PowerShell:

```powershell
New-NetFirewallRule -DisplayName "Trimble Bridge" -Direction Inbound `
  -LocalPort 8765 -Protocol TCP -Action Allow
```

---

## Part 3 — Connect the network

**Spot is the network.** There is no field router. The Jetson is wired into
Spot's payload port, and the robot console joins Spot's own Wi‑Fi AP.

Three networks that must not overlap, and none of them is a router you own:

| Link | Network | Address |
|---|---|---|
| Spot ↔ Jetson | Spot's payload port, **wired** | robot `192.168.50.3`, Jetson `192.168.50.x` |
| Spot ↔ robot console | Spot's own Wi‑Fi AP | robot `192.168.80.3`, console `192.168.80.x` |
| scanner console ↔ X7 | the scanner's own Wi‑Fi | whatever Perspective already uses |

A single Wi‑Fi radio cannot sit on two of those at once, so pick one of these.

### Option A — one machine, two radios

One Windows laptop or tablet does both jobs. Its built‑in radio stays on the
X7 (leave Perspective exactly as it works today) and a **USB Wi‑Fi adapter**
joins Spot's AP.

```text
[ X7 ] ~~scanner Wi-Fi~~ [ Windows ] ~~Spot's Wi-Fi~~ [ Spot ] --wired-- [ Jetson ]
                          built-in     192.168.80.x    .80.3/.50.3       192.168.50.x
                           + dongle
```

- One screen, one machine to carry and charge.
- The bridge app can see Perspective's export folder, so the optional
  `advance_on_file_export` and `auto_transfer` features work, and the
  **Launch Perspective** button works.
- Needs a USB adapter Windows is happy to run alongside the built‑in radio.

### Option B — two Windows tablets, no adapter

Two tablets, one radio each, one job each. Nothing to plug in.

```text
[ X7 ] ~~scanner Wi-Fi~~ [ Tablet A: Perspective ]

                         [ Tablet B: bridge app ] ~~Spot's Wi-Fi~~ [ Spot ] --wired-- [ Jetson ]
                              192.168.80.x                          .80.3/.50.3       192.168.50.x
```

- **Tablet A — scanner console.** Trimble Perspective only. Joins the X7's
  Wi‑Fi. Install nothing from this project on it.
- **Tablet B — robot console.** The bridge app only. Joins Spot's Wi‑Fi. This
  is the machine Part 2 sets up, and the one the Jetson talks to.

The two tablets **cannot see each other** — they are on different networks with
nothing between them. That is fine, because in the normal operator‑paced flow
the bridge app needs nothing from Perspective while the mission runs: tablet B
says a scan is wanted, you take it in Perspective on tablet A, then you press
**Next scan location** on tablet B. *You* are the link between them.

What you give up by splitting:

- **Leave `export_dir` blank / ignore it**, and leave `advance_on_file_export`
  and `auto_transfer` **off**. Tablet B cannot see tablet A's disk, so folder
  watching has nothing to watch. (Both are off by default anyway.)
- **Leave `perspective_exe` blank.** The Launch Perspective button would have
  nothing to launch on tablet B.
- **The final E57** lives on tablet A. Copy it across on a USB stick before
  using **Upload E57 + Finish** on tablet B, or just file it by hand and press
  Finish.

### Which to pick

Take **Option B if you already have two Windows tablets** — one radio doing one
job each is less to go wrong in a field, and neither tablet needs a driver you
had to source. Take **Option A** if you would rather carry one machine, watch
one screen, or you want the export‑folder automation.

**What talks to what** (identical either way):

| From → To | Port | Purpose |
|---|---|---|
| Jetson → Spot | 443 | robot pose, depth images, motion (Spot SDK) |
| Jetson → robot console | 8765 | asks for scans, checks status |
| robot console → Jetson | 22 (SSH) | starts/stops the robot software |

### 3.1 Check that Spot bridges its two networks

Both options depend on one thing: whether Spot forwards traffic between its
Wi‑Fi clients and the payload port. **Test this before you rely on it** — it
takes two minutes and it applies to Option A and Option B alike.

Put the robot console on Spot's Wi‑Fi (the dongle in Option A, tablet B in
Option B), then:

```powershell
ping 192.168.50.3                  # the robot, on its payload network
ping <jetson-payload-ip>           # the Jetson
ssh <user>@<jetson-payload-ip> "echo ok"
```

**If those succeed** — you are done. Use the Jetson's payload address for
`jetson_host` in the bridge app, and the robot console's Spot‑Wi‑Fi address for
`windows_advertise_host` / `TRIMBLE_WINDOWS_URL`. Nothing else to build.

**If the pings fail**, Spot is not routing between the two, and you have two
options:

- **Add a route on the robot console**, pointing the payload subnet at Spot:
  ```powershell
  route -p add 192.168.50.0 mask 255.255.255.0 192.168.80.3
  ```
  Re‑run the test. If it still fails, Spot itself is not forwarding and no
  route on the console will change that.
- **Register the bridge as a Spot payload service.** This is Boston Dynamics'
  supported answer and it does not depend on routing at all: a payload
  registers a gRPC service with Spot's directory
  (`DirectoryRegistrationKeepAlive` + `GrpcServiceRunner`), and clients reach
  it *through the robot* on port 443, with Spot doing the authentication.
  It is more work — the bridge speaks HTTP today, and SSH cannot be proxied
  this way, so `Start Mission` would have to become a command the Jetson pulls
  during its existing poll rather than one the console pushes over SSH.

Set the **same `ROS_DOMAIN_ID`** (default `42`) on the Jetson. Only the Jetson
runs ROS, so DDS never leaves it.

**✅ Success check — both directions, before the robot leaves the bench:**
```bash
# On the Jetson
curl http://<robot-console-ip>:8765/status
```
```powershell
# On the robot console
ssh <user>@<jetson-payload-ip> "echo ok"
```
The `curl` returns JSON; the `ssh` prints `ok`.

> **Why not a travel router?** It works, but it is one more thing to carry,
> charge, mount and configure, and it puts a hop between two machines already
> attached to Spot. Spot's AP reaches as far as you should be letting the robot
> walk from the operator anyway.

---

## Part 4 — Your first mission

**Work up to autonomy in three steps: rehearse, then walk it yourself, then
let it drive.** Do not skip to the end.

### 4.0 Rehearse indoors — `test` mode

Before you take anything to a site, run the whole thing with Spot standing
still:

```bash
./scripts/run_field.sh test
```

This is the full mission — real Spot connection, real depth cameras, real map,
real planners — with only the last step withheld. Every motion command is
written to a journal instead of being sent:

```bash
ros2 topic echo /infrastructure/navigation_status   # "WOULD WALK 5.6 m ..."
jq . /tmp/mission_motion_journal.jsonl              # afterwards
```

**Spot cannot move in this mode.** The software never takes a lease, and
without a lease Spot's firmware refuses motion commands — so this is a
property of the robot, not a promise from the code. It does not stand up or
power on its motors either.

What this catches, on a bench, in minutes: wrong credentials, an unsynced
clock, a camera that isn't streaming, a map that comes out mirrored, a planner
that proposes nonsense, a Trimble console that can't be reached. All the
things that are miserable to debug in a field.

Three things to know:

- The robot never moves, so **the map only grows from where you parked it**.
  Park it somewhere with something to see.
- Mission‑end conditions that depend on travel (`MISSION_MAX_EXCURSION_M`)
  never trip. Set `MISSION_MAX_STATIONS` to a small number so the run ends,
  or just Ctrl‑C when you've seen enough.
- The scan phase is real. If `TRIMBLE_WINDOWS_BRIDGE=true`, the X7 **will be
  told to scan**, from wherever it happens to be standing. Set it to `false`
  if you only want to rehearse the robot half.

### 4.1 Walk it yourself

1. **Robot console:** open Perspective, then start the bridge app.
2. **Jetson:** run the mission with **motion turned off**:
   ```bash
   ROBOT_GOAL_BRIDGE=false ./scripts/run_field.sh mission
   ```
   The software plans and *suggests* where to go but **does not drive Spot**.
   Walk Spot yourself with the tablet and watch the map fill in. Unlike `test`
   mode, the robot really moves and the map really grows — you are the legs.
3. **Confirm the pieces are alive:**
   ```bash
   ros2 topic hz /depth/points          # camera is feeding the map
   ros2 topic echo /mission/state --once # mission is progressing
   ```
4. **How scanning works:** when the robot reaches a chosen spot it **parks and
   waits** — it will *not* move on by itself. You take the scan in Perspective,
   then press **"Next scan location"** in the bridge app to release it to the
   next spot. (This is by design — the operator paces the scans.)
5. **Only when all of that is clean**, enable real driving:
   ```bash
   ROBOT_GOAL_BRIDGE=true ROBOT_GOAL_BACKEND=spot_sdk ./scripts/run_field.sh mission
   ```
   **Keep the tablet E‑Stop in your hand.**
6. **End of mission:** robot returns to its start → state shows
   `AWAITING_UPLOAD` → copy the E57 file off the X7's SD card → press
   **"Upload E57 + Finish"** in the app.

---

## Everyday use (after it's all installed)

```bash
# rehearsal: the whole pipeline, robot stays put, commands are journalled:
./scripts/run_field.sh test

# real mission, no driving (you walk Spot with the tablet):
ROBOT_GOAL_BRIDGE=false ./scripts/run_field.sh mission

# real mission, autonomous driving (E-Stop in hand):
ROBOT_GOAL_BRIDGE=true ROBOT_GOAL_BACKEND=spot_sdk ./scripts/run_field.sh mission
```

The only other mode is `./scripts/run_field.sh bench`: brings up the robot link
and the Trimble console with no mapping, planning or mission, for checking the
wiring. Run `./scripts/run_field.sh --help` for the details.

`test` mode ignores whatever `ROBOT_GOAL_BRIDGE` and `ROBOT_GOAL_BACKEND` say
in `config/field.env` and forces the recording backend, so a rehearsal cannot
turn into a real run by leftover config.

---

## Troubleshooting

**`git clone` asks for a password / "repository not found"** — the repo is
private and your GitHub account needs access, or you mistyped the URL. Log in
with a personal access token, or use the Download‑ZIP option.

**`ros2: command not found`** — you didn't load ROS in this terminal. Run
`source /opt/ros/jazzy/setup.bash` (and `source ~/ros2_ws/install/setup.bash`).

**`colcon build` fails** — usually a missing `ros-jazzy-*` package from step
1.2, or you're on Ubuntu 22.04 (see the note in 1.2). Read the first red error;
it names the missing piece.

**The robot never moves to the next scan spot** — that's *expected*. It waits
for you to press **"Next scan location"** in the bridge app. If pressing it does
nothing, the Jetson can't reach the robot console: on the Jetson, check
`curl http://<robot-console-ip>:8765/status` returns JSON with a `scans_completed`
number. If that fails, revisit Part 3 (network) and the firewall (2.4).

**Jetson can't reach the robot console, or it can't SSH the Jetson** — almost
always Spot not bridging its two networks. Re‑run the check in Part 3.1: from
the console, `ping 192.168.50.3` proves you can see the payload network at all.

**The map stays empty / the robot never picks a goal on an open site** —
check `SPOT_DEPTH_PUBLISH_FREE_RAYS=true` in `field.env`. Turning it off means
only things the cameras actually saw get into the map, and in an open yard
that is nothing at all, so no cell is ever marked free and the frontier
planner has nowhere to send the robot.

**A ring of obstacles around the robot on sloping ground** — the ground is
being read as a wall. Raise `SPOT_DEPTH_GROUND_SLOPE_TOLERANCE` (0.06 is about
3.4 degrees of grade). Raising it also blinds the near field to low clutter,
so raise it only as far as the site needs.

**A hole in the map right under the robot** — the depth cameras aren't feeding
the map. Check the point‑cloud topic exists (`ros2 topic hz /depth/points`) and
that your `MAP_DEPTH_POINTS_TOPIC` in `field.env` matches `ros2 topic list`.

**The map only ever reaches a few metres** — that is the sensor, not a fault.
Spot's stereo tops out around 4 m.

**Robot returns but misses its start spot** — Spot's visual odometry has
drifted. It needs texture and light like any camera; a blank warehouse floor in
poor light is the usual cause. (Localization is camera‑only by design — Spot's
leg‑encoder odometry is not used.)

**Spot doesn't answer** — wrong `SPOT_IP`, or it's not on the network yet. Run
`./scripts/field_preflight.sh mission` and `ping <SPOT_IP>`.

---

## Mini‑glossary

- **Repository (repo)** — the project's code, stored on GitHub. You "clone" it to
  download a copy.
- **Workspace** — the `~/ros2_ws` folder that holds the code and the built output.
- **ROS 2 / Jazzy** — the framework the robot programs run on. "Jazzy" is the
  version.
- **colcon build** — compiles this project's code so ROS can run it.
- **Occupancy map** — the 2D map of free vs. blocked space the robot builds from
  Spot's depth cameras.
- **Topic** — a named channel programs use to share data (e.g. `/depth/points`).
- **TF** — ROS's bookkeeping of where each part is in space (camera vs. robot vs.
  map).
- **Payload port / GXP** — the port on Spot's back that powers and networks the
  Jetson.
- **field.env** — your one settings file (`config/field.env`).
- **Bridge app** — the Windows program that relays scan requests between the
  Jetson and Trimble Perspective.
