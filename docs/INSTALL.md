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
| Runs | mapping, planning, driving Spot | Trimble **Perspective** | the **robot console** |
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
- Spot robot, powered, with its tablet controller. **The tablet holds the
  E‑Stop and must stay on and connected for the whole mission** — nothing in
  this software registers an E‑Stop of its own.
- An **NVIDIA Jetson Orin** (Nano/NX/AGX) mounted on Spot as a payload. If it
  has never been set up, you also need a **monitor and USB keyboard** for it
  once — or a USB‑C cable to a laptop. See [§1.0](#10-get-a-login-on-the-jetson-do-this-first).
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
- **Admin access to Spot's own web console.** You need it to enable the payload
  port, register the Jetson and the X7 as payloads, and authorize them —
  [§1.2](#12-what-you-must-do-in-spots-admin-console-first). Two of those
  steps fail *silently* if skipped, so do them first.
- Spot login: its **IP address, username, and password**.
- Trimble Perspective already installed and **paired with your X7** — confirm
  you can take a scan from Perspective alone *before* adding any of our software.

**Roughly how it goes (about half a day the first time):**
0. **A login on the Jetson** — if it has never been set up, this needs a monitor
   and keyboard, or a USB cable. Do it at a desk before the Jetson goes on Spot.
1. **Jetson** — download the code and install the robot software (most of the work).
2. **Robot console** — download the code and install the robot console app.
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
> the robot console app). No part of the ROS pipeline runs on Windows.**

| Software | **Jetson** (Ubuntu, on Spot) | **Windows** |
|---|:---:|:---:|
| ROS 2 Jazzy (+ `ros-jazzy-*` packages) | ✅ | ❌ |
| Python mapping libs (`numpy`, `opencv-python`, `pyyaml`) | ✅ | ❌ |
| Spot SDK (`bosdyn-client`) | ✅ | ❌ |
| `colcon build` of this project | ✅ | ❌ |
| **Trimble Perspective** (vendor app) | ❌ | ✅ |
| **Python 3.12 for Windows** + bridge‑app deps | ❌ | ✅ |
| This project's code (git clone) | ✅ full workspace | ✅ only the `tools/robot_console` folder is used |

In one line: **anything about ROS / Spot / the cameras → Jetson only. Anything
about Trimble Perspective → Windows only.** The two machines just message each
other over the network (Part 3).

---

## Part 1 — Set up the Jetson (the robot's computer)

### 1.0 Get a login on the Jetson (do this first)

Everything else in Part 1 is typed *on the Jetson*, which means you need an
account on it before you can start. If your Jetson has never been set up, or
you inherited it and nobody knows the password, start here.

#### What the account is, and where it gets used

A Jetson runs Ubuntu, so it has a normal Linux username and password. You will
use them in three places and nowhere else:

| Where | What it needs |
|---|---|
| `sudo` on the Jetson | the **password**, every time — this never goes away |
| `jetson_user` in the robot console app | the **username** only |
| SSH from the robot console | **neither**, after [step 6](#step-6--set-up-passwordless-ssh-from-the-console-to-the-jetson) installs a key |

That last row is the one that confuses people: **the robot console app never gets a
password.** It authenticates with an SSH key instead, which is why step 6
exists. The password is for you, sitting in front of a terminal, running
`sudo`.

#### If the Jetson has never been booted

The first boot runs Ubuntu's setup wizard, and **that is where the username and
password are created.** You cannot skip it and you cannot do it over the
network, because there is no account to connect to yet. Two ways in:

**Monitor and keyboard.** Plug an HDMI/DisplayPort monitor and a USB keyboard
into the Jetson before powering it on. Work through the wizard: language,
keyboard layout, timezone, then **create your username and password**. This is
the simplest route — do it at a desk, before the Jetson is bolted to Spot.

**USB device mode**, if you cannot get a monitor to it. Jetson developer kits
present themselves as a USB device when you connect their USB‑C port to a
laptop. Two things appear on the laptop:

```bash
# Linux/macOS — a serial console
screen /dev/ttyACM0 115200        # or: sudo minicom -D /dev/ttyACM0
```
```powershell
# Windows — a COM port. Use PuTTY in Serial mode at 115200 baud.
#   Device Manager -> Ports (COM & LPT) -> find the Jetson's COM number
```

The Jetson also appears at a fixed address over that same cable, so once the
account exists you can reach it there:

```bash
ssh <your-user>@192.168.55.1      # the Jetson, over the USB cable
```

`192.168.55.1` is NVIDIA's standard USB device‑mode address and is unrelated to
the two Spot networks in Part 3. It is a useful rescue path later, too — if you
ever break the wired network config in [§1.3](#13-give-the-jetson-a-fixed-address-on-spots-payload-port),
this cable still gets you in.

> **Custom carrier boards** may not expose USB device mode; it is a developer
> kit feature. If yours does not, you need a monitor and keyboard.

**Write the username and password down somewhere you will still have in six
months.** The username goes into the robot console app. The password is unrecoverable
without physical access and a recovery boot.

#### If somebody already set it up but the password is lost

You need physical access. Attach a monitor and keyboard, then either reset the
password from the GRUB recovery menu, or — usually faster and always cleaner —
re‑flash the Jetson with NVIDIA SDK Manager and start from a known state. If
you re‑flash, everything in Part 1 starts over.

#### Does anyone have to log in when the Jetson boots?

**No, and this is the part worth understanding.** Linux starts its services at
boot whether or not a human signs in at the console. Once
[step 3](#step-3--turn-on-the-jetsons-ssh-server) enables the SSH server, the
Jetson accepts connections from the moment it finishes booting — no keyboard,
no monitor, nobody logged in.

So the field sequence is: power Spot on, the Jetson boots, and the robot console
SSHes straight in. Nothing signs in at the Jetson itself, ever.

**✅ Check — you are ready for the rest of Part 1 when this works:**
```bash
whoami                           # prints your username — note it for later
sudo echo "sudo works"           # asks for your password, then prints
```

### 1.1 Check what you have, and install the basics

Every later step depends on your Jetson's software version, so check first, and
install the tools you'll need to download the code:

```bash
cat /etc/nv_tegra_release            # shows your JetPack/L4T version
sudo apt update
sudo apt install -y python3-pip git curl
```

This guide assumes **JetPack 6** (based on Ubuntu 24.04). If yours is older
(Ubuntu 22.04), see the note in step 1.5.

### 1.2 What you must do in Spot's admin console first

**Yes — there are things only Spot's own web console can do, and two of them
fail *silently* if you skip them.** Open `https://192.168.80.3` (on Spot's
Wi‑Fi) or `https://192.168.50.3` (on the payload port) in a browser and log in
as an admin. Do these before anything else in Part 1.

| # | What | Why it matters | Symptom if you skip it |
|---|---|---|---|
| 1 | **Enable the payload port** and confirm its network is `192.168.50.x` | It is the Jetson's only link to the robot | `ping 192.168.50.3` fails and nothing works |
| 2 | **Register the Jetson as a payload** — mass, dimensions, mount position | Spot balances around the payloads it knows about | Spot walks badly, or refuses to stand, carrying weight it does not know it has |
| 3 | **Register the X7 + tripod as a payload too** | An X7 is roughly 5–6 kg on Spot's back — the single biggest thing it carries | Same as above, and worse because it sits high |
| 4 | **AUTHORIZE the payload** — a separate click from registering it | Payload credentials are refused until a human authorizes them | **Silent failure.** Authentication just does not work, with no useful error |
| 5 | **Create a user account** for the Jetson, if you are not using payload credentials | This is what `SPOT_USERNAME` / `SPOT_PASSWORD` refer to | Authentication fails |
| 6 | **Leave Spot's Wi‑Fi in access‑point mode** (the default) | It is the field network — the robot console joins it | The robot console has nothing to connect to |

Step 4 is the one that catches people. The source comment says it plainly:

> *"The payload must be registered **and** authorized in Spot's admin console
> first; until somebody clicks that, these credentials fail silently."*

Registering a payload and authorizing it are two different actions in two
different places. A registered-but-unauthorized payload looks correct in the
console and still cannot log in.

> **Which credentials should you use?** Payload credentials
> (`SPOT_PAYLOAD_GUID` / `SPOT_PAYLOAD_SECRET`) are the better answer — the
> Jetson authenticates as *itself* rather than borrowing a person's login, so
> nothing breaks when that person's password changes. Username and password
> work too and are simpler to set up. The code accepts either and prefers
> payload credentials when both are present.

#### The E‑Stop, which is not in the admin console

Nothing in this software registers an E‑Stop endpoint, and that is deliberate —
**Spot's tablet holds the E‑Stop.** The practical consequence is easy to miss:

- The tablet must stay **powered on and connected to Spot** for the whole
  mission, even though you are not driving with it.
- If the tablet disconnects, sleeps, or wanders out of range, Spot's firmware
  rejects motion commands. The stack will keep planning and keep publishing
  goals; the robot simply will not move.
- Releasing motor control from the tablet is what lets the Jetson take the
  lease. If somebody is still holding control on the tablet, the goal bridge's
  lease acquisition fails.

This is the right arrangement — a human holds the kill switch, not a Python
process — but treat the tablet as required equipment rather than as the thing
you used during setup.

### 1.3 Give the Jetson a fixed address on Spot's payload port

**There are only three addresses in this whole system, and you choose two of
them.** Spot's are fixed by Boston Dynamics and cannot be changed:

| Machine | Address | Who decides |
|---|---|---|
| Spot, on the payload port | `192.168.50.3` | **Fixed by Spot** |
| Spot, on its own Wi‑Fi | `192.168.80.3` | **Fixed by Spot** |
| **Jetson**, wired to the payload port | `192.168.50.5` | **You pick** — any `.50.4`–`.50.99` |
| **Robot console**, on Spot's Wi‑Fi | `192.168.80.20` | **You pick** — any `.80.10`–`.80.99` |
| Scanner console, on the X7's Wi‑Fi | whatever the X7 hands out | The X7 |

The two you pick just have to be **on the right subnet, not already taken, and
never changing**. `.50.5` and `.80.20` are the values the shipped config uses,
so if you use them too, there is nothing to edit.

> **Why fixed and not DHCP?** Both machines have to find each other by address
> every time the stack starts. If the Jetson's address moves, `jetson_host` in
> the robot console app is wrong and **Start Mission** stops working, usually in a
> field, usually with no screen attached to the Jetson.

On the Jetson, find the wired interface and give it a static address:

```bash
nmcli device status                  # find the wired one, often eth0
sudo nmcli connection modify "Wired connection 1" \
  ipv4.method manual \
  ipv4.addresses 192.168.50.5/24
sudo nmcli connection up "Wired connection 1"
```

Deliberately **no gateway and no DNS**: this is a private link to the robot, not
a route to the internet. Leaving the gateway off keeps the Jetson's Wi‑Fi (if
you use one for internet) as the default route.

**✅ Success check:**
```bash
ip -4 addr show                      # shows 192.168.50.5 on the wired interface
ping -c 3 192.168.50.3               # Spot answers
```

If Spot does not answer, the cable is in the wrong port or the payload port is
disabled in Spot's admin console. Nothing later in this guide will work until
this ping does.

### 1.4 Download this project (the code)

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

### 1.5 Install ROS 2 Jazzy (the robot framework)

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

### 1.6 Install the Python libraries

**What this is:** the mapping and planning are plain math (NumPy) — there's no
AI model to install, no GPU setup. Just a few Python packages:

```bash
pip3 install numpy pyyaml
```

### 1.7 Install the Spot SDK

**What this is:** the code that lets the Jetson talk to Spot — its depth
cameras, its pose, and its motion. Listed in `requirements-field.txt`:

```bash
cd ~/ros2_ws
pip3 install --user -r requirements-field.txt
```

### 1.8 The depth cameras (nothing to install)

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
> `config/site.env` turns it on.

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

### 1.9 (Optional) Fused localization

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

### 1.10 Build the software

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

### 1.11 Configure your site settings

**What this is:** the settings are split across three files so that pulling new
code never collides with anything you typed on the robot:

| File | In git? | What goes in it |
|---|---|---|
| `config/site.env` | yes | every mission setting — change it on your computer and push |
| `config/credentials.env` | no | Spot's username and password, typed once on the robot |
| `config/local.env` | no | optional: a setting that should differ on this one robot |

Later files win over earlier ones. The only one you have to create is the
credentials file:

```bash
cd ~/ros2_ws
cp config/credentials.env.example config/credentials.env
chmod 600 config/credentials.env
nano config/credentials.env      # SPOT_USERNAME and SPOT_PASSWORD
```

Don't edit `config/site.env` on the robot itself: git would refuse the next pull
that changes it, and the robot would quietly keep running old code. Put a
robot-specific value in `config/local.env` instead.

Check in `config/site.env` that:
- `SPOT_IP` is how the Jetson reaches Spot.
- `OPERATOR_CONSOLE_URL` is the robot console on Spot's Wi‑Fi, e.g.
  `http://192.168.80.20:8765` (you'll finalize this in Part 3). The console
  also sends its own address every time it starts a mission, which overrides
  this.

Everything else has a working default. There is no camera driver to point at:
Spot's depth cameras are published by our own node on `/depth/points`, and
`MAP_DEPTH_POINTS_TOPIC` already matches. You can confirm it once the stack is
running:

```bash
ros2 topic hz /depth/points
```

### 1.12 Check the install

There is no simulator — the depth cameras are Spot's own, so the robot is the
test rig. Power Spot on and put it on the payload network, then work outward
from the cheapest check:

```bash
./scripts/field_preflight.sh mission   # SDK installed? Spot answering?
./scripts/run_field.sh test            # the whole pipeline, robot stays put
```

If the preflight passes but `test` cannot authenticate, the usual cause is an
unauthorized payload — [§1.2](#12-what-you-must-do-in-spots-admin-console-first)
step 4. That failure produces no useful error on this side; the fix is a click
in Spot's console.

`test` mode is the rehearsal that the missing simulator would have given you.
It connects to Spot for real and runs the entire mission, but writes every
motion command to a journal instead of sending it — no lease is taken, so
Spot cannot move. See [§4.0](#40-rehearse-indoors--test-mode).

---

## Part 2 — Set up the robot console

This machine runs our small **robot console** app — and **nothing from
Part 1**: no ROS, no Spot SDK, no camera driver, no `colcon build`. Just
Python 3.12 and the console.

In Option A it also runs Trimble Perspective, but that is a separate program
the console does not talk to. The console never drives the scanner: it tells
you when the robot wants a scan, and watches the folder Perspective exports
into. Any scanner would work the same way.

### 2.0 Get the code onto the robot console

The robot console app is part of the same project, so you need the code here too. Two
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

### 2.2 Install and start the robot console app

In a Command Prompt, go into the folder you just downloaded, then:

```text
cd tools\robot_console
"Install Windows Dependencies.bat"
py console_app.py
```
(or just double‑click **`Launch Robot Console.bat`**.)

**✅ Success check:** a window titled "TxDOT Inspection Console"
opens, and a browser dashboard appears at `http://127.0.0.1:8765`.

### 2.3 Point it at the Jetson

In the app's **Settings** tab:

| Setting | Value |
|---|---|
| `jetson_workspace` | `~/ros2_ws` |
| `jetson_mode` | `mission` |
| `jetson_host` | **leave for now** — [Part 3 step 7](#step-7--point-the-two-machines-at-each-other) |
| `jetson_user` | **leave for now** — same step |
| `windows_advertise_host` | **leave for now** — same step |
| `mission_output_dir` | where the final E57 file is saved |
| `auto_transfer` | **off** — scans stay on the scanner's SD card |
| `export_dir` | **Option A only** — Perspective's scan export folder. Leave it alone in Option B; this machine cannot see the scanner tablet's disk. |
| `scanner_exe` | **Option A only** — lets the app launch Perspective. Blank in Option B. |

### 2.4 Leave the network settings for Part 3

Two settings — `jetson_host` and `windows_advertise_host` — need addresses you
do not have yet. Part 3 step 7 fills them in, along with the firewall rule the
Jetson needs to reach this app. Finish the rest of the Settings tab now and
come back to those.

---

## Part 3 — Connect the network

**Spot is the network.** There is no field router, and you do not configure one.
The Jetson is wired into Spot's payload port; the robot console joins Spot's own
Wi‑Fi. Everything below is done in order — each step has a check, and if a check
fails, stop there rather than continuing.

### The whole picture, in three addresses

| Machine | Address | Where it comes from |
|---|---|---|
| Spot, payload port | `192.168.50.3` | Fixed by Spot |
| Spot, its own Wi‑Fi | `192.168.80.3` | Fixed by Spot |
| **Jetson** | `192.168.50.5` | **You set it** — [§1.3](#13-give-the-jetson-a-fixed-address-on-spots-payload-port) |
| **Robot console** | `192.168.80.20` | Spot's Wi‑Fi assigns it; you read it off |
| Scanner console | the X7's own network | Perspective already handles this |

Three networks that must never overlap: `192.168.50.x` (payload port),
`192.168.80.x` (Spot's Wi‑Fi), and whatever the X7 uses. A single Wi‑Fi radio
cannot be on two at once, which is the whole reason for the choice in step 1.

**What has to talk to what** — only three flows, and they are the same in both
options:

| From → To | Port | Carries |
|---|---|---|
| Jetson → Spot | 443 | depth images, pose, motion commands |
| Jetson → robot console | 8765 | "a scan is wanted", status polling |
| robot console → Jetson | 22 (SSH) | Start Mission / Stop Mission |

---

### Step 1 — Choose Option A or Option B

There are two Windows jobs — **scanner console** (Perspective, on the X7's
Wi‑Fi) and **robot console** (the robot console app, on Spot's Wi‑Fi). One radio cannot
do both.

**Option A — one machine, two radios.** Built‑in radio stays on the X7; a USB
Wi‑Fi adapter joins Spot.

```text
[ X7 ] ~~scanner Wi-Fi~~ [ Windows ] ~~Spot's Wi-Fi~~ [ Spot ] --wired-- [ Jetson ]
                          built-in     192.168.80.x    .80.3/.50.3       192.168.50.5
                           + dongle
```

**Option B — two Windows tablets.** One radio each, one job each, nothing to
plug in.

```text
[ X7 ] ~~scanner Wi-Fi~~ [ Tablet A: Perspective ]

                         [ Tablet B: robot console ] ~~Spot's Wi-Fi~~ [ Spot ] --wired-- [ Jetson ]
                             192.168.80.20                        .80.3/.50.3       192.168.50.5
```

**Take Option B if you already own two Windows tablets.** One radio doing one
job is less to go wrong in a field, and neither machine needs a driver you had
to source. Take Option A if you would rather carry one machine and watch one
screen, or you want the export‑folder automation.

In Option B the two tablets **cannot see each other**, and that is fine: in the
operator‑paced flow the console needs nothing from Perspective while the mission
runs. Tablet B says a scan is wanted, you take it on tablet A, you press **Next
scan location** on tablet B. *You* are the link. What you give up: `export_dir`,
`advance_on_file_export`, `auto_transfer` and `scanner_exe` (all off or
blank by default anyway), and the final E57 needs carrying across on a USB
stick.

---

### Step 2 — Wire the Jetson to Spot

1. Ethernet cable from the Jetson to **Spot's payload port (GXP)** on its back.
2. Power the Jetson from the payload port, or its own supply.
3. Power Spot on and wait for it to finish booting.

**✅ Check — on the Jetson:**
```bash
ip -4 addr show          # 192.168.50.5 on the wired interface
ping -c 3 192.168.50.3   # Spot answers
```

If the address is missing, redo [§1.3](#13-give-the-jetson-a-fixed-address-on-spots-payload-port).
If the address is right but the ping fails, the payload port is off in Spot's
admin console — [§1.2](#12-what-you-must-do-in-spots-admin-console-first)
step 1.

---

### Step 3 — Turn on the Jetson's SSH server

The robot console starts and stops the mission over SSH, so the Jetson must
accept connections.

```bash
sudo apt install -y openssh-server
sudo systemctl enable --now ssh
systemctl is-active ssh          # prints: active
```

**✅ Check — on the Jetson, prove it accepts a local connection:**
```bash
ssh $USER@192.168.50.5 "echo ok"      # prints: ok (asks for your password)
```

The robot console app needs your Jetson **username** — the one from [§1.0](#10-get-a-login-on-the-jetson-do-this-first). `whoami` prints it if you have forgotten.

---

### Step 4 — Join the robot console to Spot's Wi‑Fi

On the **robot console** (the dongle in Option A, tablet B in Option B), open
Wi‑Fi settings and connect to Spot's network. The SSID and password are in
Spot's admin console under its Wi‑Fi settings.

In Option A, make sure the **built‑in** radio stays on the X7's network. You
should end up with two active adapters on two different networks.

**✅ Check — on the robot console:**
```powershell
ipconfig                                    # your 192.168.80.x address
Test-NetConnection 192.168.80.3 -Port 443   # Spot answers on its Wi-Fi
```

Write down the `192.168.80.x` address. That is the value for
`windows_advertise_host` in step 7, and **leaving it blank is the most common
reason scan prompts never appear** — blank falls back to `listen_host`, so the
Jetson is told to post to `0.0.0.0` and nothing arrives, with no error.

---

### Step 5 — Check you can reach the Jetson through Spot

The robot console is on `192.168.80.x` and the Jetson is on `192.168.50.x`, so
this depends on Spot forwarding between them. **It does** — confirmed on
hardware — but check yours before relying on it.

**On the robot console:**

```powershell
Test-NetConnection 192.168.50.5 -Port 22
```

`TcpTestSucceeded : True` means you are through. Note the `SourceAddress` it
prints — that is this machine's address on Spot's Wi-Fi, and you need it in
step 7.

> **Do not use `ping` for this.** ICMP is filtered on this path even when TCP
> works, so ping reports failure on a link that is fine. This was measured, not
> assumed: a console that could not ping the Jetson at all reached its SSH port
> on the first try. Test the port you actually care about.

**If `TcpTestSucceeded` is False**, work down this list:

1. **Are you on Spot's Wi-Fi at all?**
   ```powershell
   Test-NetConnection 192.168.80.3 -Port 443
   ```
   False here means the Wi-Fi is the problem, not the routing.

2. **Is the Jetson's SSH server running?** On the Jetson,
   `systemctl is-active ssh` should print `active`. Step 3.

3. **Does Windows know the path?**
   ```powershell
   Get-NetRoute -DestinationPrefix "192.168.50.0/24"
   ```
   Nothing listed means no route. Add one, in an **Administrator** PowerShell:
   ```powershell
   route -p add 192.168.50.0 mask 255.255.255.0 192.168.80.3
   ```
   `-p` makes it permanent. Re-run the test.

4. **Look for a forwarded port on Spot itself.** Some configurations relay to
   the payload on the robot's own address rather than routing to it — a
   different mechanism, and one no routing test can see:
   ```powershell
   foreach ($p in 20000..20100) {
     $c = New-Object System.Net.Sockets.TcpClient
     $w = $c.BeginConnect("192.168.80.3", $p, $null, $null)
     if ($w.AsyncWaitHandle.WaitOne(200)) {
       try { $c.EndConnect($w); Write-Host "open: $p" } catch {}
     }
     $c.Close()
   }
   ```
   If something answers, use `192.168.80.3` for `jetson_host` and set
   `ssh_command` to `ssh -p <that port>`.

5. **Last resort: put the Jetson on Spot's Wi-Fi too.** It has a radio, and it
   keeps its wired link for the robot itself, so the two jobs stay separate.
   Use the Jetson's `192.168.80.x` address for `jetson_host`; `SPOT_IP` stays
   `192.168.50.3`.

---

### Step 6 — Set up passwordless SSH from the console to the Jetson

**Do not skip this.** The robot console app runs `ssh` without a terminal attached, so
a password prompt has nothing to type into — **Start Mission** would hang with
no error. It needs a key.

**On the robot console**, in a **normal PowerShell — not "Run as
administrator"**. Elevating can switch you to a different Windows account with
a different `C:\Users\...` profile and therefore a different `.ssh` folder. A
key made in the elevated prompt is invisible to the robot console app, which runs as
the ordinary interactive user. Confirm which account you are before you start,
and use that same one to launch the app:

```powershell
whoami                                       # note this; the app must run as this account
ssh-keygen -t ed25519 -C "robot-console"     # press Enter at every prompt
type $env:USERPROFILE\.ssh\id_ed25519.pub    # copy this whole line
```

Leave the passphrase empty. A passphrase is another prompt with no terminal to
appear in, so it fails the same way a password does.

**On the Jetson**, paste that line into its authorized keys:

```bash
mkdir -p ~/.ssh && chmod 700 ~/.ssh
nano ~/.ssh/authorized_keys      # paste the line, save with Ctrl+O, Ctrl+X
chmod 600 ~/.ssh/authorized_keys
```

**✅ Check — on the robot console, in that same normal PowerShell. It must
print `ok` with no password prompt:**
```powershell
ssh <jetson-user>@192.168.50.5 "echo ok"
```

If it still asks for a password, the two usual causes are the account mismatch
above, and permissions on the Jetson — `sshd` ignores `authorized_keys` when
the home directory, `.ssh`, or the file itself is writable by anyone else:

```bash
chmod 755 ~ && chmod 700 ~/.ssh && chmod 600 ~/.ssh/authorized_keys
sudo tail -30 /var/log/auth.log     # prints the exact reason a key was refused
```

If it asks for a password, the key is not in place — check the file has exactly
one line per key and the permissions above are right.

> **First connection asks about a fingerprint.** Answer `yes` once, from a
> terminal, so it is remembered. The app cannot answer that prompt either.

---

### Step 7 — Point the two machines at each other

**On the robot console**, in the robot console app's **Settings** tab:

| Setting | Value |
|---|---|
| `jetson_host` | `192.168.50.5` — or the Jetson's `192.168.80.x` address if you took the Wi‑Fi fallback in step 5 |
| `jetson_user` | the Jetson username — run `whoami` **on the Jetson** to get it. It is whatever was typed into the first-boot wizard, and is often not what you expect. |
| `windows_advertise_host` | **this machine's** `192.168.80.x` from step 4. Never leave this blank — see step 4. |
| `jetson_mode` | `test` for the first runs, `mission` after |

**In `config/site.env`** (push it, or put it in `config/local.env` on the Jetson):

```bash
OPERATOR_CONSOLE_URL=http://192.168.80.20:8765   # the console's address, step 4
```

Both machines now know where the other one is. These two values are the whole
of the cross‑machine configuration.

---

### Step 8 — Open the Windows firewall

Windows blocks the Jetson silently otherwise. In an **Administrator**
PowerShell on the robot console:

```powershell
New-NetFirewallRule -DisplayName "Robot Console" -Direction Inbound `
  -LocalPort 8765 -Protocol TCP -Action Allow
```

---

### Step 9 — Prove both directions work

Start the robot console app on the robot console, then run both of these. **Do this on
the bench, before the robot goes anywhere.**

**From the Jetson → console:**
```bash
curl http://192.168.80.20:8765/status
```
Returns a line of JSON. If it times out: the app is not running, the firewall
rule in step 8 is missing, or the address is wrong.

**From the console → Jetson:**
```powershell
ssh <jetson-user>@192.168.50.5 "echo ok"
```
Prints `ok`, no password prompt. If it asks for one, redo step 6.

**Both must pass.** They are independent: `curl` failing means no scan prompts;
`ssh` failing means **Start Mission** does nothing.

---

### Networking checklist

| ✓ | Step | Proof it worked |
|---|---|---|
| | 1 · Option A or B chosen | — |
| | 2 · Jetson wired to Spot | `ping 192.168.50.3` on the Jetson |
| | 3 · SSH server on | `systemctl is-active ssh` prints `active` |
| | 4 · Console on Spot's Wi‑Fi | `Test-NetConnection 192.168.80.3 -Port 443` |
| | 5 · Console can reach the Jetson | `Test-NetConnection 192.168.50.5 -Port 22` |
| | 6 · SSH key installed | `ssh ... "echo ok"` with no password |
| | 7 · Both addresses configured | — |
| | 8 · Firewall opened | — |
| | 9 · Both directions tested | `curl` returns JSON **and** `ssh` prints `ok` |

> **`ROS_DOMAIN_ID`** stays at its default of `42` and needs setting only on the
> Jetson. Only the Jetson runs ROS, so DDS traffic never leaves it.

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
that proposes nonsense, a robot console that cannot be reached. All the
things that are miserable to debug in a field.

Three things to know:

- The robot never moves, so **the map only grows from where you parked it**.
  Park it somewhere with something to see.
- Mission‑end conditions that depend on travel (`MISSION_MAX_EXCURSION_M`)
  never trip. Set `MISSION_MAX_STATIONS` to a small number so the run ends,
  or just Ctrl‑C when you've seen enough.
- The scan phase is real. If `OPERATOR_CONSOLE_BRIDGE=true`, the X7 **will be
  told to scan**, from wherever it happens to be standing. Set it to `false`
  if you only want to rehearse the robot half.

### 4.1 Walk it yourself

1. **Robot console:** open Perspective, then start the robot console app.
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
   then press **"Next scan location"** in the robot console app to release it to the
   next spot. (This is by design — the operator paces the scans.)
5. **Only when all of that is clean**, enable real driving:
   ```bash
   ROBOT_GOAL_BRIDGE=true ROBOT_GOAL_BACKEND=spot_sdk ./scripts/run_field.sh mission
   ```
   **Keep the tablet E‑Stop in your hand.**
6. **End of mission:** robot returns to its start → state shows
   `AWAITING_UPLOAD` → press **"Finish Mission"** in the console. The
   mission manager waits in that state until you do, so the run does not
   end on its own. The E57 stays on the scanner; tick `Ask for a scan file
   when Finish Mission is pressed` in Settings if you want the console to
   file a copy alongside the mission output.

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
and the robot console with no mapping, planning or mission, for checking the
wiring. Run `./scripts/run_field.sh --help` for the details.

`test` mode ignores whatever `ROBOT_GOAL_BRIDGE` and `ROBOT_GOAL_BACKEND` say
in the config and forces the recording backend, so a rehearsal cannot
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
for you to press **"Next scan location"** in the robot console app. If pressing it does
nothing, the Jetson can't reach the robot console: on the Jetson, check
`curl http://<robot-console-ip>:8765/status` returns JSON with a `scans_completed`
number. If that fails, revisit [Part 3 step 9](#step-9--prove-both-directions-work) and
the firewall ([step 8](#step-8--open-the-windows-firewall)).

**Jetson can't reach the robot console, or the console can't SSH the Jetson** —
work through these in order, they are the three real causes:

1. **The console cannot reach the Jetson.** From the console,
   `Test-NetConnection 192.168.50.5 -Port 22` — not `ping`, which is filtered
   on this path and reports failure on a link that works. If it fails, redo
   [step 5](#step-5--check-you-can-reach-the-jetson-through-spot) — the
   permanent route usually fixes it.
2. **Start Mission does nothing, silently.** Run
   `ssh <jetson-user>@192.168.50.5 "echo ok"` in a terminal and read which of
   the three failures you get:
   - *asks about a fingerprint* — answer `yes` once here; the app cannot.
   - *asks for a password* — the key is not installed.
     [Step 6](#step-6--set-up-passwordless-ssh-from-the-console-to-the-jetson).
   - *`Permission denied (publickey,password)` after the right password* —
     the **username** is wrong. Run `whoami` on the Jetson and use that.
     This reads like a password problem and is not one.
3. **No scan prompts appear.** `windows_advertise_host` does not match what
   `ipconfig` reports on the console, so the Jetson is calling back on an
   address nobody is listening at. Recheck
   [step 7](#step-7--point-the-two-machines-at-each-other).

**The map stays empty / the robot never picks a goal on an open site** —
check `SPOT_DEPTH_PUBLISH_FREE_RAYS=true` in `config/site.env`. Turning it off means
only things the cameras actually saw get into the map, and in an open yard
that is nothing at all, so no cell is ever marked free and the frontier
planner has nowhere to send the robot.

**A ring of obstacles around the robot on sloping ground** — the ground is
being read as a wall. Raise `SPOT_DEPTH_GROUND_SLOPE_TOLERANCE` (0.06 is about
3.4 degrees of grade). Raising it also blinds the near field to low clutter,
so raise it only as far as the site needs.

**A hole in the map right under the robot** — the depth cameras aren't feeding
the map. Check the point‑cloud topic exists (`ros2 topic hz /depth/points`) and
that your `MAP_DEPTH_POINTS_TOPIC` in `config/site.env` matches `ros2 topic list`.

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
- **site.env / credentials.env** — the mission settings (in git) and Spot's login (on the robot only).
- **Bridge app** — the Windows program that relays scan requests between the
  Jetson and Trimble Perspective.
