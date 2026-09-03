# Prompt for a fresh Claude Code session

Copy everything below the line into a new session started in `~/ros2_ws`.

---

I want to train an RL policy that replaces the frontier **scoring** function in
my Spot cave-exploration stack, and I want the result to be one file I can drop
into this workspace.

## Read these first, in this order

1. `tools/cavesim/README.md` — a testbed that already exists. Pure numpy, no
   ROS, no GPU. Runs an exploration episode against a procedural cave in a few
   seconds and scores it against ground truth.
2. `tools/cavesim/frontier.py` — **this is the entire integration contract.**
3. `src/defect_detection/defect_detection/field/infrastructure_planner.py`,
   the `select_frontier` method — the code you are proposing to change.

Run `python3 tools/cavesim/run_eval.py --seeds 4 --goals 30` before writing
anything, so you have the baseline in front of you.

## Read this finding before you commit to the project

The testbed says the frontier **scorer may not be the bottleneck**. On four
procedural caves, with dropout disabled entirely, exploration declared itself
finished while ~3,000 frontier cells were still on the map inside the
exploration radius — and **only 0.4% of them ever reached the scorer.** They
were eliminated as unreachable by `travel_distance_field` first. Two shipping
defaults cause it:

- `exploration_max_goal_travel_m = 8.0` bounds the Dijkstra, so anything
  further than 8 m on foot is `inf`. Lifting it to 60 m took reachable
  frontier from 0.4% to 33.4%.
- `exploration_travel_grid_resolution_m = 0.25` makes `grid_utils.coarsen`
  keep a 2×2 block only when all four cells are FREE. Frontier cells sit on
  the ragged edge of observed free space, so their blocks are usually not
  all-free and get eroded out of the travel graph. Removing the coarsening
  took it from 33.4% to **99.3%**.

**Your first task is to reproduce or refute that measurement.** If it holds, a
learned scorer cannot recover those frontiers — they are filtered two steps
before scoring — and the honest answer is to fix the reachability gate first
and re-measure whether scoring is worth learning at all. Tell me that plainly
if that is what you find. Do not train a policy to work around a bug.

## If scoring really is the bottleneck, here is the contract

Deliver **one file** plus a weights file:

```
tools/cavesim/policy_scorer.py      # or wherever you like, one module
tools/cavesim/policy_weights.onnx   # or .npz
```

exposing exactly this:

```python
def score(features: np.ndarray) -> np.ndarray:
    """features: (N, 8) float32, one row per gated frontier candidate.
       returns:  (N,)   float32, highest wins."""
```

Feature order is fixed by `frontier.FEATURE_NAMES` and must not change:

```
0 size_cells     cluster size in map cells
1 travel_m       distance on foot through observed free space
2 straight_m     straight-line distance
3 detour_ratio   travel / straight
4 from_home_m    distance from the mission start pose
5 heading_cos    cos(angle between robot heading and the cluster)
6 extent_m       cluster bounding-box diagonal
7 unknown_touch  mean unknown neighbours per frontier cell
```

Swapping it in must be a one-line change:

```python
loop.run_episode(cave, rig, params, dropout, policy_scorer.score, ...)
```

## Hard constraints

- **Do not modify anything under `src/`** without telling me first. That is the
  code that runs on the robot.
- **Do not reimplement field code in the simulator.** `tools/cavesim/realcode.py`
  imports the shipping functions; use them. `tools/cavesim/params.py` parses
  the launch file for every mission setting; do not hardcode one. A second
  implementation is the drift the whole testbed exists to prevent.
- **No new runtime dependency on the Jetson beyond `onnxruntime`.** Training
  can use torch; inference on the robot must not need it. `requirements-field.txt`
  is currently `bosdyn-client` and `pyserial` only.
- The policy scores **already-gated** candidates. It must not bypass the
  reachability, minimum-distance, maximum-travel or exploration-radius gates —
  those are what stop a bad policy proposing an impossible goal.
- No GPU on this machine. If training needs one, say so and give me a script I
  can run elsewhere rather than pretending it trained.

## How you must measure success

The baseline is `frontier.heuristic_scores`, which is the shipping rule
`size * exp(-travel / travel_decay)` — same inputs, so the comparison is fair.

- Train on one set of cave seeds, report on a **held-out** set you never
  trained on. Say which seeds were which.
- Report coverage, phantom_free, phantom_lures and m2_per_m_walked for both,
  across at least 8 held-out caves, with the spread and not just the mean.
- Run it under `--sensor random` too. The dropout parameters in
  `dropout.py` are **guesses, not measurements** — a policy that only wins at
  one dropout setting has overfitted to an invented sensor.
- If the policy does not clearly beat the heuristic, say so. "No better than
  the one-line rule" is a completely acceptable and useful result, and I would
  much rather have it than a policy that looks good on the seeds it saw.

## Deployment, for context

The planner's entire output contract is a `PoseStamped` on
`/infrastructure/inspection_goal`. Once a scorer wins in the testbed, wiring it
in means a new node publishing the same message on the same topic, selected by
a launch flag — nothing downstream changes. `./scripts/run_field.sh test`
already runs the whole mission with the robot stationary and journals every
motion command, so a trained policy can be watched proposing real goals against
a real map before it ever moves the robot. Do not build that part yet; get a
scorer that actually wins first.
