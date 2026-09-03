# cavesim — a testbed for the frontier planner

Scores the shipping exploration planner against ground truth it cannot see.
Pure numpy, no ROS, no GPU, no new dependencies. A run is a few seconds.

```bash
python3 tools/cavesim/run_eval.py --seeds 4 --goals 30
python3 tools/cavesim/run_eval.py --sensor perfect      # no dropout, for contrast
python3 tools/cavesim/run_eval.py --png /tmp/map.png    # truth | map | errors
```

This is a development tool. It is **not** part of the field stack: nothing
here is built by colcon, launched, or installed on the Jetson.

## The one rule

**Never reimplement field code here.** `realcode.py` imports the shipping
functions — `deproject`, `free_ray_endpoints`, `gate_obstacle_height`,
`clip_rays_to_band`, `PointCloudToOccupancy.integrate`, `trace_free`,
`cluster_cells`, `unknown_adjacent`, `travel_distance_field` — and the
harness calls those. `params.py` parses `defect_detection.launch.xml` for
every mission setting rather than keeping a copy. If the harness needs a
behaviour the field code will not expose, widen the seam in the field code.
A second implementation is the drift this whole thing exists to prevent.

## What is real and what is invented

| | source |
|---|---|
| map, free rays, height gate, clustering, travel field | **the shipping code** |
| every mission parameter | **`defect_detection.launch.xml`** |
| cave geometry | invented (procedural, seeded) |
| camera extrinsics and intrinsics | **INVENTED** — see `rig.py` |
| dropout model | **INVENTED** — see `dropout.py` |

The two invented pieces are why absolute numbers here are not predictions.
Use `--sensor random` and read the spread, not the mean, until a fixture
captured off the robot replaces `Rig.placeholder` and recorded field
captures replace the guessed dropout rates.

## Why dropout and not Gaussian noise

Spot's depth fails by returning *nothing*, not by returning a wrong number.
That is a different code path: `free_ray_endpoints` turns a no-return into a
ray that clears cells out to the sensing horizon. Gaussian noise on a valid
return never reaches that branch, so a sim with only range noise leaves the
mechanism that makes open ground mappable completely untested. Run
`--sensor perfect` against `--sensor guessed` to see the size of the gap.

## Metrics

- **coverage** — of the ground a robot could really stand on inside the
  exploration radius, how much the map ended up calling FREE.
- **phantom_free** — of the cells the map calls FREE, how many are really
  solid. This is dropout made visible: a correlated blob of missing returns
  clears a corridor through a wall that is not there.
- **phantom_lures** — goals the planner chose that the robot could not
  actually reach, because the map was wrong about them.
- **m2_per_m_walked** — coverage bought per metre of battery.

## Calibrating it (the part that is still missing)

1. Record real `get_image` responses and transform snapshots from Spot on
   a supervised run (`ROBOT_GOAL_BRIDGE=false ./scripts/run_field.sh mission`).
2. Fit P(no return | range, incidence) and a spatial correlation length
   from that corpus; put the numbers in `DropoutModel`.
3. Capture intrinsics and extrinsics off the robot into a fixture and load
   it with `Rig.from_fixture`. Refresh after any payload remount.

Until then, treat this as a tool for comparing *changes* to the planner,
not for predicting field performance.
