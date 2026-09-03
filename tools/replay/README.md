# Replaying a recorded mission

Every `mission` and `test` run records what the cameras saw to
`~/inspection_sessions/<timestamp>/`. This reads one back.

```bash
python3 tools/replay/replay.py SESSION --info          # what is in it
python3 tools/replay/replay.py SESSION --ply site.ply  # for CloudCompare
python3 tools/replay/replay.py SESSION --still out.png # one figure
python3 tools/replay/replay.py SESSION --frames out/   # a PNG per frame
```

Needs numpy, and matplotlib only for the images. **No ROS, no Spot SDK** — copy
a session off the Jetson and it opens on any laptop.

## Why this exists

Nothing else in the stack keeps the depth data. The occupancy map is a 2D
flattening of it and the mission summary is a few poses, so without this there
is no way to check a map against the site it came from, work out why a frontier
looked promising, or show anyone what happened.

## The three outputs

| Flag | For |
|---|---|
| `--ply` | One merged cloud. Open in CloudCompare, MeshLab, Blender or Open3D. This is the one to hand a surveyor and the one to measure against. |
| `--still` | A top-down figure: everything seen, plus the path the robot walked. Good in a report. |
| `--frames` | A PNG per frame, with the map building up. Turn into a video with the `ffmpeg` line the tool prints. |

## Colouring

`--color height` (default) reads best — it shows the site.

`--color camera` is the extrinsics check as a picture. Look straight down:
**five contiguous wedges forming a ring** means the extrinsics are right. A
mirrored map means a sign error on the optical `+y`, which is otherwise nearly
invisible because the ground still looks like a plane.

## Session format

```
session/
  meta.json        what produced it, and with what settings
  index.jsonl      one line per frame: time, robot pose, byte range
  points.f32       every frame's points, appended, raw float32
  accumulated.ply  written as it goes and again at the end
```

Five float32 columns per point — `x, y, z, camera, ray` — which is what the
depth publisher puts on the wire. Both files are append-only, so a session
killed with Ctrl-C loses at most the frame being written.

Keeping `ray` means a replay can distinguish something the cameras *saw* from a
direction they merely proved was *empty*. That distinction is most of what makes
open ground mappable and is invisible in a plain xyz cloud. Free rays are not
recorded by default (they are not surfaces and they are most of the points in
the open) — set `RECORD_FREE_RAYS=true` when that is the question.

## Size

About 2 MB per minute at the defaults — 5 cm voxels, 6000 points per frame,
2 Hz. A 20-minute mission is roughly 40 MB. `RECORD_MAX_SESSION_MEGABYTES`
(2000 by default) stops recording rather than filling the Jetson's disk; a full
disk would stop ROS logging and the mission summary too, not just this.

Turn it down with `RECORD_EVERY_N=2` (half the frames) or a coarser
`RECORD_VOXEL_SIZE_M`.

## Reading a session in your own code

```python
import sys; sys.path.insert(0, 'src/defect_detection')
from defect_detection.field.cloud_session import SessionReader

reader = SessionReader('~/inspection_sessions/session_20260903_141500')
points = reader.frame(0)          # (N, 5): x, y, z, camera, ray
poses  = reader.trajectory()      # (M, 3): x, y, yaw
merged = reader.accumulate(voxel_size=0.05)
```
