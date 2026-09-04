# Robot Console (Windows)

The Windows companion app for the Jetson ROS pipeline. It starts and stops the
robot, shows what the robot is doing, and asks the operator for a scan when the
robot reaches a vantage. The Jetson stays focused on ROS 2 — depth-camera
localization, mapping, and robot goals.

**It does not talk to any scanner.** There is no scanner SDK, API, or vendor
integration here. The console can launch your scanning software's `.exe` as a
convenience and it watches the folder that software exports into, but the scan
itself is entirely the operator's job. A Trimble X7 is what this project was
built around; a Faro or a Leica would work the same way.

It provides:

- A small Tkinter UI, plus a browser dashboard on the same port.
- One button to SSH into the Jetson, build, and launch ROS.
- One button to stop ROS on the Jetson.
- HTTP endpoints the Jetson calls:
  - `POST /scan_request`
  - `POST /waypoint_arrived`
  - `POST /jetson_ready`
  - `POST /process_status`
  - `GET /health`, `GET /status`
- Optional launch of your scanning software.
- Optional export-command hook, if your scanner has a CLI.
- Automatic watch/copy of completed `.las`, `.laz`, or `.e57` files from the
  export folder to a Jetson-accessible scan folder.
- Wi-Fi-friendly LAS/LAZ reduction before transfer, so full raw scans stay on
  the console.

## Install on the Windows tablet or laptop

1. Install Python 3.12 for Windows and enable `Add python.exe to PATH`.
2. Copy this repository, or at least `tools\robot_console`, onto the machine.
3. Double-click:

```text
tools\robot_console\Install Windows Dependencies.bat
```

Then launch the app with:

```text
tools\robot_console\Launch Robot Console.bat
```

Or manually:

```powershell
py tools\robot_console\console_app.py
```

## Settings

The tab is grouped, and only the first group has to be right before a mission
will start. The rest is set once at install or belongs to the optional scan
hand-off, so those groups open collapsed — click a heading to fold it.

**Robot** — the four that matter.

- `Jetson host/IP` and `Jetson SSH user`. The user must match `whoami` on the
  Jetson, and the SSH key must belong to the **Windows account that launches
  this app** — see `docs/INSTALL.md` step 6.
- `This PC, as the Jetson sees it` — from `ipconfig`, the adapter on Spot's
  Wi-Fi. The Jetson posts scan requests and status back to this address.
- `Mode` — `mission` walks the robot, `test` records what it would have done.

**Scan hand-off** — all optional. Whether the console asks for a scan at each
vantage, whether a new export releases the robot on its own, whether Finish
Mission asks for a file, and where your scanning software lives and exports to.

**Appearance** — agency logo, open the dashboard on startup.

**Connection (advanced)** — workspace path, listen host/port, the ssh command,
and overrides for the remote start/stop commands. Leave the command fields
blank to use the ones the app builds.

**Copy scans to the Jetson (legacy)** — off by default and normally left that
way. No scan feeds localization, mapping or planning, so the Jetson has no use
for one; these exist for debugging the old path.

Press `Start Mission`. The app runs:

```text
cd ~/ros2_ws
colcon build --symlink-install --packages-select defect_detection
OPERATOR_CONSOLE_BRIDGE=true OPERATOR_CONSOLE_URL=http://CONSOLE_IP:8765 \
  ./scripts/run_field.sh mission
```

`Stop Mission` stops ROS on the Jetson. Nothing is copied back: scans stay on
the scanner and this console, and mission artifacts stay on the Jetson.

## The buttons

| Button | What it does |
|---|---|
| `Start Mission` | SSH to the Jetson, build, launch ROS |
| `Stop Mission` | Stop ROS on the Jetson |
| `Next Scan Location` | Release the robot from SCAN to the next vantage |
| `Finish Mission` | Close the run. **Required** — see below |
| `Open Browser Dashboard` | The same controls in a browser |

`Finish Mission` is not cosmetic. When the robot gets back to its start pose
the mission manager enters `AWAITING_UPLOAD` and stays there: the run ends when
the operator says it ends, not on a timer. Pressing it writes the mission
summary and stands the pipeline down.

It does not upload anything. If you do want the console to file a scan file
next to the mission output, tick `Ask for a scan file when Finish Mission is
pressed` in Settings — off by default, because most runs leave the E57 on the
scanner.

## The scan phase is operator-paced

When the robot reaches a chosen vantage it parks in SCAN and waits. The Jetson
requests a scan and the app shows it, but the robot does **not** move on until
you press `Next scan location` (the mission tab or the browser dashboard). Take
the scan in your own software, then press it to release the robot.

A new export appearing in the watched folder is logged but, by default, does
not release the robot on its own — tick `Release robot automatically when a new
export appears` in Settings for hands-off behaviour.

## Starting the Jetson without this app

```bash
ros2 launch defect_detection defect_detection.launch.xml \
  operator_console_bridge:=true \
  operator_console_url:=http://CONSOLE_IP:8765
```

## Renamed from `trimble_perspective_bridge`

The old names still work:

| Old | New |
|---|---|
| `tools/trimble_perspective_bridge/windows_app.py` | `tools/robot_console/console_app.py` |
| `~/.trimble_perspective_bridge.json` | `~/.robot_console.json` (old file is read once and migrated) |
| `perspective_exe` setting | `scanner_exe` |
| `TRIMBLE_WINDOWS_BRIDGE` | `OPERATOR_CONSOLE_BRIDGE` |
| `TRIMBLE_WINDOWS_URL` | `OPERATOR_CONSOLE_URL` |
| `TRIMBLE_REFERENCE_SCAN_ON_START` | `OPERATOR_CONSOLE_REFERENCE_SCAN_ON_START` |
| `TRIMBLE_SCAN_TIMEOUT_SEC` | `OPERATOR_CONSOLE_SCAN_TIMEOUT_SEC` |
| ROS node `trimble_windows_bridge` | `operator_console_bridge` |

`run_field.sh` accepts the old environment names and prints a notice telling
you to rename them. The ROS node name is a clean break — rebuild the workspace.
